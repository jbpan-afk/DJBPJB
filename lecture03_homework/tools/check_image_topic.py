#!/usr/bin/python3
"""订阅一个 sensor_msgs/Image 话题，检查消息是否自洽、画面是否真的在刷新。

用途：实机验收时不必盯着 rviz 猜，跑一条命令就能证明
  - data 长度 == step × height（元信息与像素对得上，不会斜切/错行）
  - header.stamp 严格递增（时间戳确实来自新帧，不是同一个值重复发）
  - 首末帧像素不同（确实在取新帧，不是一直重发同一个缓冲区）

用法：
  python3 tools/check_image_topic.py                      # 默认 /itl/camera/image_raw
  python3 tools/check_image_topic.py --topic /other/topic --frames 20
"""
import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Probe(Node):
    def __init__(self, topic: str):
        super().__init__('image_probe')
        self.msgs = []
        # 用与发布端一致的 sensor data QoS；用 reliable 订阅 best_effort 发布端会直接不匹配
        self.sub = self.create_subscription(
            Image, topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg: Image):
        self.msgs.append(msg)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/itl/camera/image_raw')
    parser.add_argument('--frames', type=int, default=12, help='收到这么多帧后开始判定')
    args = parser.parse_args()

    rclpy.init()
    node = Probe(args.topic)
    try:
        while rclpy.ok() and len(node.msgs) < args.frames:
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass

    if len(node.msgs) < args.frames:
        print(f'FAIL 只收到 {len(node.msgs)} 帧（期望 {args.frames}），话题是否在发布？')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    first = node.msgs[0]
    ok = True
    print(f'topic={args.topic}  encoding={first.encoding}  '
          f'width={first.width} height={first.height} step={first.step} '
          f'frame_id={first.header.frame_id}')
    print(f'header.stamp={first.header.stamp.sec}.{first.header.stamp.nanosec:09d}')
    print(f'data_bytes={len(first.data)}  step*height={first.step * first.height}')

    if len(first.data) != first.step * first.height:
        print('FAIL data 长度 != step*height（元信息与像素不一致）')
        ok = False

    stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in node.msgs]
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        print('FAIL header.stamp 不是严格递增')
        ok = False
    else:
        print(f'stamp 单调递增，首末间隔 {(stamps[-1] - stamps[0]) / 1e9:.3f} s')

    if node.msgs[0].data == node.msgs[-1].data:
        print('FAIL 首末帧完全相同：可能一直在发布同一块缓冲区')
        ok = False
    else:
        print('首末帧不同：发布的是新帧')

    print('RESULT:', 'PASS' if ok else 'FAIL')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
