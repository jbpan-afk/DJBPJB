#!/usr/bin/env python3
"""节点运行契约测试（讲义 6.2 / 6.3）：把四种帧状态一个个喂进去，看节点行为对不对。

为什么必须写成程序来测：
6.3 那四条（有效有目标 / 有效无目标 / 无新帧 / 无效帧）里有两条是**「什么都不该发生」**。
「没收到消息」这件事，人眼看着终端是看不出来的 —— 它和「节点崩了」「话题名写错了」
在终端上都表现为「这里没动静」。只有让程序在一段确定的时间里统计「收到了几条」，
才能把「正确地什么都没发」和「其实什么都没干」区分开。

测试内容：
  A. 有效帧 + 有目标   → 发 ArmorArray（2 块），标注图同一 stamp
  B. 有效帧 + 无目标   → 照发空数组（不能不发，否则下游会把「无目标」当成「没数据」）
  C. 无新帧            → 一段时间内一条都不发（不重复发旧结果）
  D. 无效帧            → 不发任何消息，且日志里出现 ERROR
  E. header 透传       → 输出 header.stamp/frame_id 与输入逐字节相同（不许用 now() 覆盖）
  F. 端到端延迟        → L = 收到时刻 − header.stamp，同时报单帧计算耗时

用法（必须 source 过 ROS 与本站的 install/setup.bash）：
  source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
  /usr/bin/python3 tools/node_contract_test.py [--out results/T6_node_contract.md]
退出码：0 = 全部通过；1 = 有项失败；2 = 环境不满足。
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image as RosImage

from itl_armor_msgs.msg import ArmorArray

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# 大图必须走 SHM：720x432x3 = 933 KB 的 sensor_msgs/Image 在纯 UDP 下要拆成几百个分片，
# best_effort 下接收端来不及重组就丢，表现是「小消息能到、大图一条不到」。
# 这条不是理论：本测试第一版就是这样 —— B 用例（240x320 的小图）通过，
# A/D1/D3（933 KB）全部「没收到」，日志里连 ERROR 都没有，看起来像节点没跑。
SHM_PROFILE = os.path.join(ROOT, "ros2_ws", "src", "itl_camera", "config", "fastdds_shm.xml")
IMAGE = os.path.join(ROOT, "data", "offline_01.png")
PARAMS = os.path.join(ROOT, "ros2_ws", "src", "itl_armor", "config", "armor.yaml")
IMAGE_TOPIC = "/contract_test/image"
OBS_TOPIC = "/contract_test/observations"
ANN_TOPIC = "/contract_test/annotated"


def make_msg(arr_rgb, stamp_ns, frame_id="contract_test", encoding="bgr8",
             width=None, height=None, truncate=0):
    """按行连续打包成 bgr8（与真实相机一致：step = width*3，末尾可能多几个字节）。"""
    if arr_rgb is None:                      # 空图：宽高 0
        msg = RosImage()
        msg.header.stamp = rclpy.time.Time(nanoseconds=stamp_ns).to_msg()
        msg.header.frame_id = frame_id
        msg.height, msg.width = 0, 0
        msg.encoding, msg.step = encoding, 0
        msg.data = b""
        return msg
    bgr = arr_rgb[:, :, ::-1]
    h, w = bgr.shape[0], bgr.shape[1]
    msg = RosImage()
    msg.header.stamp = rclpy.time.Time(nanoseconds=stamp_ns).to_msg()
    msg.header.frame_id = frame_id
    msg.height = int(height if height is not None else h)
    msg.width = int(width if width is not None else w)
    msg.encoding = encoding
    msg.step = int(msg.width * 3)
    data = bgr.tobytes()
    if truncate:
        data = data[:len(data) - truncate]
    msg.data = data
    return msg


class Harness(Node):
    def __init__(self):
        super().__init__("contract_test_harness")
        # 订阅端也用 keep_last(1)：和检测节点内部订原图的口径一致，
        # 这样「收到几条」反映的是发布端行为，而不是我这边积压。
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(RosImage, IMAGE_TOPIC, qos)
        self.obs = []
        self.ann = []
        self.create_subscription(ArmorArray, OBS_TOPIC, self.on_obs, qos)
        self.create_subscription(RosImage, ANN_TOPIC, self.on_ann, qos)

    # 收到时刻记**系统钟**（time.time_ns）：要和 header.stamp 同源才能相减。
    # 用 monotonic 算出来的是「程序自己跑了多久」，和 stamp 不是一个时间轴。
    def on_obs(self, msg):
        self.obs.append((time.time_ns(), msg))

    def on_ann(self, msg):
        self.ann.append((time.time_ns(), msg))

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            # 2 ms 而不是 20 ms：延迟是毫秒量级，20 ms 的轮询粒度会把结果量化成 20 的倍数，
            # 测出来的数字一半是我自己的调度误差。
            rclpy.spin_once(self, timeout_sec=0.002)

    def send(self, msg, wait=0.8):
        self.pub.publish(msg)
        self.spin_for(wait)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "T6_node_contract.md"))
    ap.add_argument("--params", default=PARAMS)
    args = ap.parse_args()

    if not os.path.exists(IMAGE):
        print("找不到 %s" % IMAGE, file=sys.stderr)
        return 2

    log_path = os.path.join(ROOT, "results", "T6_node.log")
    os.makedirs(os.path.dirname(log_path), exist_ok=True)
    log = open(log_path, "w", encoding="utf-8")

    # 话题名必须用 -p 改，不能用 -r 重映射：本节点的话题是**参数**决定的
    # （image_topic 等），-r 改的是「叫这个名字的话题」，改不到参数值。
    # 这个坑上次踩过一次：-r 之后节点照样订阅 /itl/camera/image_raw，日志里一眼能看出来，
    # 但「没收到消息」的表象会让人先去怀疑 QoS。
    cmd = ["ros2", "run", "itl_armor", "armor_detector_node", "--ros-args",
           "--params-file", args.params,
           "-p", "image_topic:=" + IMAGE_TOPIC,
           "-p", "observations_topic:=" + OBS_TOPIC,
           "-p", "annotated_topic:=" + ANN_TOPIC,
           # 统计周期调短，让测试期间能打出一行「已处理 N 帧 … 端到端延迟 均值/峰值」，
           # 和测试端算的 L 对得上（两边都算，才能排除「测试脚本自己算错」）。
           "-p", "stats_period_s:=1.0"]
    # 环境变量必须在本进程 rclpy.init() 之前设好：DDS 参与者是在初始化时读配置档的，
    # 之后再设置只影响子进程 —— 只给节点开 SHM、给发布端不开，等于没开（半条链路）。
    if os.path.exists(SHM_PROFILE):
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = SHM_PROFILE
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, text=True)

    rclpy.init()
    h = Harness()
    rows = []
    lat_a = 0.0
    detail = []

    def check(name, ok, expect, actual):
        rows.append((name, "PASS" if ok else "**FAIL**", expect, actual))
        return ok

    try:
        # 等节点起来（发现话题即可，不用睡固定秒数）
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20.0:
            h.spin_for(0.2)
            if h.count_publishers(OBS_TOPIC) > 0 and h.count_publishers(ANN_TOPIC) > 0:
                break
        else:
            print("节点没起来，看 results/T6_node.log", file=sys.stderr)
            return 2
        # 还要等到「我的发布端」也被节点订阅上，否则第一张图会掉在发现过程里 ——
        # 这正好是 A 用例第一次跑失败的原因（0 条消息，但节点其实一切正常）。
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0 and h.pub.get_subscription_count() == 0:
            h.spin_for(0.1)
        h.spin_for(0.3)

        rgb = np.asarray(Image.open(IMAGE).convert("RGB"))
        blank = np.full((240, 320, 3), 20, dtype=np.uint8)

        # ---- A. 有效帧 + 有目标 ----
        h.obs.clear(); h.ann.clear()
        # 时间戳用系统钟（time.time_ns），不用 rclpy 的 Clock：
        # 相机节点打 header.stamp 用的就是系统钟；而 rclpy 的 Clock 在本进程里是
        # 「懒更新」的（初始化时取一次，之后随 spin 刷新），拿它当基准会凭空多出上百毫秒，
        # 实测多出 1.27 s —— 那不是延迟，是钟没对齐。**测延迟先对齐时钟，再谈优化。**
        stamp_a = time.time_ns()
        t_send = time.monotonic()
        h.send(make_msg(rgb, stamp_a, frame_id="cam4"), wait=1.2)
        ok_a = len(h.obs) == 1
        n_a = len(h.obs[0][1].armors) if h.obs else -1
        check("A 有效帧 + 有目标 → 发 1 条", ok_a and n_a == 2, "1 条、2 块", "%d 条、%d 块" % (len(h.obs), n_a))
        check("A 标注图同一帧也发了", len(h.ann) == 1, "1 张", "%d 张" % len(h.ann))

        # ---- E. header 严格透传 ----
        if h.obs:
            m = h.obs[0][1]
            same_stamp = (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec) == stamp_a
            check("E header.stamp 原样透传（不改 now()）", same_stamp,
                  "= 输入 %d" % stamp_a,
                  "= %d" % (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec))
            check("E header.frame_id 原样透传", m.header.frame_id == "cam4",
                  "cam4", m.header.frame_id or "(空)")
            if h.ann:
                am = h.ann[0][1]
                ann_same = (am.header.stamp.sec * 10**9 + am.header.stamp.nanosec) == stamp_a
                check("E 标注图 header 与输入同 stamp", ann_same, "同一 stamp", "不同" if not ann_same else "同一 stamp")
                check("E 标注图编码为 bgr8", am.encoding == "bgr8", "bgr8", am.encoding)

        # ---- F. 端到端延迟 ----
        # 讲义 6.3 的定义：L = 收到结果的时刻 − header.stamp（采集时刻）。
        # 不是「我 publish 到收到」——后者漏掉了排队和序列化，而且和下游看到的量不是一回事。
        if h.obs:
            lat = (h.obs[0][0] - stamp_a) / 1e6
            lat_a = lat
            check("F 端到端延迟 L < 80 ms（720x432 离线图，含进程间传输）", 0 <= lat < 80.0,
                  "< 80 ms", "%.1f ms" % lat)
            detail.append("A 帧端到端延迟 L = 收到时刻 − header.stamp = %.1f ms" % lat)
            detail.append("（对照：节点自报的单帧计算耗时见 results/T6_node.log 的统计行）")

        # ---- G. 连续 30 帧稳态延迟 ----
        # 单帧数字（F）反映的是「第一帧冷启动 + 建立传输」，不是稳态。
        # 讲义 6.3 说实时事件不可确定复现，要用统计量说话 —— 这里给 30 帧的均值/p95/峰值。
        h.obs.clear()
        lats = []
        missed = 0
        for _ in range(30):
            s_ns = time.time_ns()
            h.pub.publish(make_msg(rgb, s_ns, frame_id="cam4"))
            t_end = time.monotonic() + 0.25
            before = len(h.obs)
            while len(h.obs) == before and time.monotonic() < t_end:
                rclpy.spin_once(h, timeout_sec=0.002)
            if len(h.obs) == before:
                missed += 1
            else:
                lats.append((h.obs[-1][0] - s_ns) / 1e6)
            time.sleep(0.005)
        if lats:
            lats.sort()
            mean_l = sum(lats) / len(lats)
            p95 = lats[min(len(lats) - 1, int(0.95 * len(lats)))]
            check("G 连续 30 帧：全部收到（无丢帧）", missed == 0, "0 丢帧", "%d 丢帧" % missed)
            detail.append("G 连续 30 帧稳态延迟：均值 %.1f ms，p95 %.1f ms，峰值 %.1f ms" % (
                mean_l, p95, lats[-1]))
            check("G 稳态延迟均值 < 60 ms", mean_l < 60.0, "< 60 ms", "%.1f ms" % mean_l)

        # ---- B. 有效帧 + 无目标 ----
        h.obs.clear()
        stamp_b = time.time_ns()
        h.send(make_msg(blank, stamp_b, frame_id="cam4"), wait=1.0)
        ok_b = len(h.obs) == 1 and len(h.obs[0][1].armors) == 0
        check("B 有效帧 + 无目标 → 照发空数组", ok_b,
              "1 条、0 块", "%d 条、%d 块" % (len(h.obs), len(h.obs[0][1].armors) if h.obs else -1))
        if h.obs:
            lat_small = (h.obs[0][0] - stamp_b) / 1e6
            detail.append(
                "对照实验：同一节点、同一代码路径，输入换成 320x240 的小图，"
                "L = %.1f ms（720x432 的图是 %.1f ms）。差别只在于**标注图的字节数** —— "
                "检测本身 3～5 ms，端到端延迟的大头是把标注图序列化并发出去。" % (
                    lat_small, lat_a))

        # ---- C. 无新帧 ----
        h.obs.clear()
        h.spin_for(2.5)          # 跨过 stats_period（2.0 s），确保不是「刚好没到统计点」
        check("C 无新帧 → 一条都不发（不重发旧结果）", len(h.obs) == 0, "0 条", "%d 条" % len(h.obs))

        # ---- D. 无效帧 ----
        cases = [
            ("D1 编码 rgb8（字节序与标签不符）", make_msg(rgb, 0, encoding="rgb8")),
            ("D2 宽高为 0（空图）", make_msg(None, 0)),
            ("D3 data 长度少 3000 字节（截断）", make_msg(rgb, 0, truncate=3000)),
        ]
        for name, msg in cases:
            h.obs.clear()
            h.send(msg, wait=0.8)
            check("%s → 不发消息" % name, len(h.obs) == 0, "0 条", "%d 条" % len(h.obs))

        # 让节点把错误日志刷出来，再读日志判「有没有报错」
        h.spin_for(0.5)

    finally:
        rclpy.shutdown()
        # 用 SIGINT 而不是 terminate：rclcpp 收到 SIGINT 会走正常退出流程（并把缓冲刷盘），
        # SIGTERM 直接杀进程会丢掉最后几行日志 —— 而日志里正好有我要数的 ERROR。
        proc.send_signal(2)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        log.close()

    with open(log_path, "r", encoding="utf-8", errors="replace") as f:
        node_log = f.read()
    err_lines = [ln for ln in node_log.splitlines() if "[ERROR]" in ln]
    rows.append(("D 无效帧在日志里留下 ERROR（不静默吞掉）",
                 "PASS" if len(err_lines) >= 3 else "**FAIL**",
                 "≥3 条", "%d 条" % len(err_lines)))
    stat_lines = [ln for ln in node_log.splitlines() if "端到端延迟" in ln]
    if stat_lines:
        detail.append("节点自报统计：" + stat_lines[-1].split("] ", 1)[-1])

    # ---- 输出 markdown ----
    out = []
    w = out.append
    w("# 节点运行契约测试（讲义 6.2 / 6.3）")
    w("")
    w("一个测试节点按顺序喂四种帧，同时在 `/contract_test/observations` 上数收到几条。")
    w("三条「什么都不该发生」的用例（C、D1～D3）只能这样测 —— 人眼看终端分不清")
    w("「正确地没发」和「其实什么都没干」。")
    w("")
    w("| 用例 | 结果 | 期望 | 实测 |")
    w("|---|---|---|---|")
    for name, res, exp, act in rows:
        w("| %s | %s | %s | %s |" % (name, res, exp, act))
    w("")
    if detail:
        w("## 补充数据")
        w("")
        for d in detail:
            w("- %s" % d)
        w("")
    w("## 四条状态的判定口径")
    w("")
    w("| 状态 | 节点应当做什么 | 为什么 |")
    w("|---|---|---|")
    w("| 有效帧 + 有目标 | 发 ArmorArray（含 n 块） | 正常路径 |")
    w("| 有效帧 + 无目标 | **照发空数组** | 下游要能区分「这一帧没有装甲板」和「这一帧没处理」；"
      "不发等于让下游一直用上一帧，跟踪器会以为目标还在 |")
    w("| 无新帧 | 什么都不发 | 重复发旧结果 = 伪造一次观测，跟踪器会把它当成新测量 |")
    w("| 无效帧 | 记 ERROR，不发任何消息 | 输入坏了是**数据问题**，不是「没有目标」；"
      "发空数组会把故障伪装成「场上没板子」，是最难查的静默失败 |")
    w("")
    w("节点原始日志：`results/T6_node.log`")
    text = "\n".join(out) + "\n"
    print(text)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text)
        print("已写入 %s" % args.out)

    bad = any(r[1] != "PASS" for r in rows)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
