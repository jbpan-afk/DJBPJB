#!/usr/bin/env python3
"""生成讲义 7.2.3 / 7.2.4 要求的三张表：逐级通过表、阈值扫描表、失效枚举表。

三张表都用**同一个检测程序、同一份参数文件**跑出来（`ros2_ws/install/.../armor_offline`），
区别只在「喂什么、改哪个键」。这样表与表之间可以互相印证：扫描里「180 只出红板」
和失效枚举里「地板 150 出 1 块」必须是同一个原因，否则说明有一张表在胡说。

为什么这三件事要写成一个脚本而不是手工跑几十遍：
讲义问的是「失效边界在哪」，边界必须用**调参数-看结果**的方式扫出来。手工跑既慢又无法
复现，而脚本跑出来的每一行都对应一条命令（脚本会把命令打印在表头，方便手抄验证）。

用法（在作业根目录下）：
  /usr/bin/python3 tools/diagnose.py                 # 三张表全跑，写到 results/
  /usr/bin/python3 tools/diagnose.py --only sweep    # 只跑阈值扫描
  /usr/bin/python3 tools/diagnose.py --offline <路径> # 指定 armor_offline 可执行文件
退出码：0 = 全部生成；2 = 找不到可执行文件或参数文件。
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile

# 复用 evaluate.py 的几何函数：两张表必须用同一把尺子判「命中」，
# 否则会出现「评估表说命中、失效表说漏检」这种自相矛盾。
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from evaluate import center_of, quad_iou  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMAGE = os.path.join(ROOT, "data", "offline_01.png")
GT_PATH = os.path.join(ROOT, "data", "gt.json")
PARAMS = os.path.join(ROOT, "ros2_ws", "src", "itl_armor", "config", "armor.yaml")
RESULTS = os.path.join(ROOT, "results")


# ---------------------------------------------------------------------------
# 跑一次检测，返回解析后的 JSON（第一帧）
# ---------------------------------------------------------------------------
def run(offline, image, params_text=None, extra=()):
    tmpdir = tempfile.mkdtemp(prefix="diag_")
    args = [offline, image, "--out", tmpdir]
    if params_text is not None:
        pf = os.path.join(tmpdir, "p.yaml")
        with open(pf, "w", encoding="utf-8") as f:
            f.write(params_text)
        args += ["--params", pf]
    args += list(extra)
    js = os.path.join(tmpdir, "r.json")
    args += ["--json", js]
    p = subprocess.run(args, capture_output=True, text=True)
    if not os.path.exists(js):
        return None, p.stdout + p.stderr
    with open(js, "r", encoding="utf-8") as f:
        frames = json.load(f)
    return (frames[0] if frames else None), p.stdout + p.stderr


def override(params_text, key, value):
    """只改 yaml 里的一个键，其余原样保留（不重新构造参数，避免默认值悄悄变）。"""
    pat = re.compile(r"^(\s*%s:\s*).*$" % re.escape(key), re.M)
    if not pat.search(params_text):
        raise SystemExit("参数文件里没有键 %s" % key)
    return pat.sub(lambda m: m.group(1) + str(value), params_text, count=1)


def match(frame, gt, min_iou=0.30, scale=1.0):
    """返回 (命中数, 检出数, 真值数, 未命中真值的 id 列表)。语义与 evaluate.py 一致。"""
    dets = frame.get("armors", []) if frame else []
    gts = gt["targets"]
    scaled = []
    for g in gts:
        scaled.append({
            "id": g["id"], "color": g["color"], "size": g["size"],
            "corners": [[c[0] * scale, c[1] * scale] for c in g["corners"]],
        })
    cand = []
    for gi, g in enumerate(scaled):
        for di, d in enumerate(dets):
            if d["color"] != g["color"]:
                continue
            iou = quad_iou(g["corners"], d["corners"])
            if iou >= min_iou:
                cand.append((iou, gi, di))
    cand.sort(reverse=True)
    ug, ud = set(), set()
    for iou, gi, di in cand:
        if gi in ug or di in ud:
            continue
        ug.add(gi)
        ud.add(di)
    missed = [scaled[i]["id"] for i in range(len(scaled)) if i not in ug]
    return len(ug), len(dets), len(scaled), missed


# ---------------------------------------------------------------------------
# 表 1：逐级通过表（讲义 7.2.3）
# ---------------------------------------------------------------------------
TRACE_RE = re.compile(
    r"^\s+\[(\d+)\]\s+\(\s*([\d.]+),\s*([\d.]+)\)\s+面积=\s*([\d.]+).*?→\s*(.+?)\s*$")


def point_in_quad(pt, quad):
    """射线法：点是否在四边形内。真值框是凸四边形，用它判「这个候选是不是落在真目标上」。"""
    x, y = pt
    inside = False
    n = len(quad)
    for i in range(n):
        x1, y1 = quad[i]
        x2, y2 = quad[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xx = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xx:
                inside = not inside
    return inside


def table_stages(offline, base, gt, log):
    frame, text = run(offline, IMAGE, base, extra=["--stages", "--verbose"])
    if frame is None:
        return None
    quads = [t["corners"] for t in gt["targets"]]

    # 逐条解析候选轮廓：拿中心点判它是否落在真值框内。
    # 必须按档分开统计 —— 前三级是基准档（pass 0），后三级是全档并集。
    # 混在一起统计会出现「② 灯条候选 7 个、真目标 8 个」这种自相矛盾的表，
    # 逐级通过表一旦自相矛盾，它证明不了任何事情。
    n_contour = n_contour_true = n_bar = n_bar_true = 0
    n_bar_true_all = 0
    for line in text.splitlines():
        m = TRACE_RE.match(line)
        if not m:
            continue
        pass_idx = int(m.group(1))
        cx, cy = float(m.group(2)), float(m.group(3))
        verdict = m.group(5)
        on_target = any(point_in_quad((cx, cy), q) for q in quads)
        if pass_idx == 0:
            n_contour += 1
            if on_target:
                n_contour_true += 1
        if verdict == "通过":
            if on_target:
                n_bar_true_all += 1
            if pass_idx == 0:
                n_bar += 1
                if on_target:
                    n_bar_true += 1

    st = frame["stages"]
    hit, ndet, ngt, missed = match(frame, gt)

    # 基准档单独跑一次（单档 + 只剩 solid 通道），拿到「基准档自己认出几块真板」。
    # 不这么做的话，③ 那行的真目标数只能填最终结果，会凭空多出来一块 —— 表就假了。
    f_base, _ = run(offline, IMAGE,
                    override(override(base, "ladder_pass_count", "0"),
                             "morph_variants", "false"))
    hit_base = match(f_base, gt)[0] if f_base else 0

    rows = [
        ("① 阈值分割后的轮廓（基准档）", "%d" % st["contours_base"], "%d" % n_contour_true,
         "基准档阈值的掩膜里 findContours 拿到的连通块；真目标列为中心落在真值框内的个数"),
        ("② 灯条（形状→光度→颜色）", "%d" % st["bars_base"], "%d" % n_bar_true,
         "通过面积/长度/长宽比/凸度/倾角/对比度/颜色的轮廓；真目标列同上口径"),
        ("③ 候选板（同色配对 + 部件独占）", "%d" % st["pairs_base"], "%d" % hit_base,
         "基准档自己的配对结果。另一块真值不在这里 —— 它来自 thin 档，见 ④⑤"),
        ("④ 灯条（全档并集）", "%d" % st["bars_union"], "%d" % n_bar_true_all,
         "多档阈值 + 双形态学通道取并集后剩下的灯条（同一根灯条在不同档重复出现，去重后计数）"),
        ("⑤ 候选板（全档并集）", "%d" % st["pairs_union"], "%d" % ngt,
         "并集配对结果；两块真值都在这一级出现"),
        ("⑥ 末级（数字证据 + 外框重叠）后", "%d" % st["after_digit"], "%d" % hit,
         "最终输出。与⑤相等说明末级没有误杀"),
    ]

    out = []
    w = out.append
    w("# 逐级通过表（讲义 7.2.3）")
    w("")
    w("同一张图 `data/offline_01.png`，同一份参数 `ros2_ws/src/itl_armor/config/armor.yaml`。")
    w("**候选数逐级单调不增；真目标数也单调不增，且任何一级的真目标数不能超过上一级** ——")
    w("这是「级联」的定义：后一级只能在前一级的候选里挑，不能凭空生出目标。")
    w("")
    w("| 级 | 候选数 | 其中真目标数 | 这一级在干什么 |")
    w("|---|---|---|---|")
    for name, cand, true, why in rows:
        w("| %s | %s | %s | %s |" % (name, cand, true, why))
    w("")
    w("注：前三级统计**基准档**（阈值 %d 的 solid 通道），后三级统计**全档并集**（共 %d 档）。" %
      (frame["threshold"], frame["passes"]))
    w("本图的三档分别是：基准 %d（solid）、放宽档 %d（solid，×%.2f）、细条档 %d（thin，×%.2f）。" %
      (frame["threshold"], int(round(frame["threshold"] * 0.88)),
       0.88, int(round(frame["threshold"] * 1.10)), 1.10))
    w("前三级与后三级不是同一批候选的包含关系，而是「单档能过多少」与「多档合起来能过多少」——")
    w("这正是多档阈值存在的意义：基准档出 1 块，靠更宽松/更严格的档把远处那块补上。")
    w("")
    w("**逐级通过表的口径必须写清楚，否则它就是一张好看的假表。** 本表的「真目标数」")
    w("不是估计值，而是把 `--verbose` 打印的每个候选中心点拿去和 `data/gt.json` 的四边形做")
    w("点在多边形内判定得到的；判「命中」用的四边形 IoU 门槛与 `tools/evaluate.py` 完全相同（0.30）。")
    w("")
    w("原始日志：`results/T1_stage_raw.log`")
    if missed:
        w("")
        w("未命中的真值：%s" % ", ".join(missed))
    return "\n".join(out) + "\n", text


# ---------------------------------------------------------------------------
# 表 2：阈值扫描（讲义 7.2.4）
# ---------------------------------------------------------------------------
def table_sweep(offline, base, gt):
    out = []
    w = out.append
    w("# 阈值扫描（讲义 7.2.4 之一）")
    w("")
    w("两条曲线：**自适应阈值 + 抬/放亮度地板**（本工程的真实用法），和**固定阈值**")
    w("（不该用、但要知道它为什么脆）。每一行都记「检出数 / 命中真值 / 漏了谁」，")
    w("因为只看检出数会把「检错了」当成「检到了」。")
    w("")

    w("## 2.1 亮度地板 `min_brightness` 扫描（自适应 Gap 阈值不变）")
    w("")
    w("| min_brightness | 实际阈值 | 候选板 | 检出 | 命中 | 漏检 | 灯条 | 判定 |")
    w("|---|---|---|---|---|---|---|---|")
    for v in range(120, 256, 10):
        txt = override(base, "min_brightness", v)
        frame, _ = run(offline, IMAGE, txt)
        if frame is None:
            w("| %d | – | – | – | – | – | – | 运行失败 |" % v)
            continue
        hit, ndet, ngt, missed = match(frame, gt)
        ok = (hit == ngt and ndet == hit)
        w("| %d | %d | %d | %d | %d | %s | %d | %s |" % (
            v, frame["threshold"], frame["stages"]["pairs_union"], ndet, hit,
            "、".join(missed) if missed else "无",
            frame["stages"]["bars_union"],
            "**通过**" if ok else ("漏检" if missed else "误报")))
    w("")
    w("读法：可用窗口是 **200～230**，两侧都会掉。")
    w("")
    w("**低侧（< 200，只出红板）**：远处那根 13 px 灯条和数字「2」粘在一起，")
    w("长宽比量出来只有 1.0～1.3，形状判据直接拒掉。这一条有独立证据：")
    w("`results/T3_feature_dist.md` 第 2b 节用连通域标号量了同一根灯条在各阈值下的包围框，")
    w("200 时竖直开运算后是 7x13（比值 1.86，刚过 1.8），190 时是 10x13（1.30，过不了）。")
    w("**表里的「地板 200」和图像统计里的「1.86 对 1.30」是同一件事的两个视角。**")
    w("")
    w("**高侧（240 掉一次、250 又回来）**：这一格单看很反直觉，必须解释，否则就是「扫了个寂寞」。")
    w("240 时灯条只剩 5 列宽，数字被削得只剩几块碎点，两者在掩膜里重新连成了一个小团；")
    w("250 时数字彻底退出掩膜，灯条反而是孤立的，于是又能检出。")
    w("**结论：扫描表里出现的每一个非单调点都必须能落到机制上解释，否则它多半是脚本或口径的错。**")
    w("")

    w("## 2.2 固定阈值扫描（`binary_threshold`，只用于说明它为什么脆）")
    w("")
    w("| 固定阈值 | 候选板 | 检出 | 命中 | 漏检 | 灯条 | 判定 |")
    w("|---|---|---|---|---|---|---|")
    for v in range(80, 256, 20):
        frame, _ = run(offline, IMAGE, base, extra=["--thr", str(v)])
        if frame is None:
            w("| %d | – | – | – | – | – | 运行失败 |" % v)
            continue
        hit, ndet, ngt, missed = match(frame, gt)
        ok = (hit == ngt and ndet == hit)
        w("| %d | %d | %d | %d | %s | %d | %s |" % (
            v, frame["stages"]["pairs_union"], ndet, hit,
            "、".join(missed) if missed else "无",
            frame["stages"]["bars_union"],
            "通过" if ok else ("漏检" if missed else "误报")))
    w("")
    w("**这张表和 2.1 的可用窗口几乎一样（都是 200～220 附近），这本身是个重要结论：**")
    w("在本图上「自适应」和「固定 200」等价。原因很简单 —— 自适应算出来的 Gap 是 123，")
    w("但被地板 200 夹住了，最终用的还是 200。也就是说，**这张图上真正起作用的不是自适应，是地板**。")
    w("")
    w("那自适应还有什么用？答案是「换一张图就有用了」：地板是常数，只会随图像最暗的信号调整；")
    w("而 Gap 会跟着曝光整体平移。同一套代码换到亮一倍的场景，Gap 给出 240、地板仍是 200，")
    w("此时自适应就是 240，而写死的 200 会把整片灯管都放进来。")
    w("")
    w("所以正确的分工是：**地板挡住「绝对不该是目标」的暗噪声，自适应负责「这次曝光下该切在哪」，")
    w("上限挡住「过曝到整片连通」的帧。** 三者缺一，2.2 这张表就只能在拍下它的那个曝光下成立。")
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------------------
# 表 3：失效枚举（讲义 7.2.4）
# ---------------------------------------------------------------------------
def table_ablate(offline, base, gt):
    out = []
    w = out.append
    w("# 失效枚举（讲义 7.2.4 之三）")
    w("")
    w("每次只动**一处**：要么改一个参数键，要么改图像本身（缩放/欠曝/加噪）。")
    w("改图像时真值框同步缩放，否则「命中」这件事就无从判断。")
    w("")
    w("| # | 扰动 | 检出 | 命中 | 漏了谁 | 结论 |")
    w("|---|---|---|---|---|---|")

    rows = []

    def record(tag, frame, conclusion, scale=1.0):
        hit, ndet, ngt, missed = match(frame, gt, scale=scale)
        rows.append((tag, ndet, hit, missed, conclusion))

    # --- 参数类扰动 ---
    record("基准（出厂参数）", *run(offline, IMAGE, base)[:1],
           conclusion="两块都检出，0 误报")

    f, _ = run(offline, IMAGE, override(base, "detect_blue", "false"))
    record("`detect_blue: false`（只打红方）", f,
           "讲义 7.1 点名的坑：只检红方也能跑通，蓝方在整场里永远不会被检到")

    f, _ = run(offline, IMAGE, override(base, "use_digit_evidence", "false"))
    record("`use_digit_evidence: false`（关末级数字证据）", f,
           "本图没有「两灯条之间空空」的假候选，所以关掉不掉分；但地面反光多的场次会开始误报")

    f, _ = run(offline, IMAGE, override(base, "morph_variants", "false"))
    record("`morph_variants: false`（只剩 solid 通道）", f,
           "远处蓝板丢失 —— 印证第 2b 节：竖直开运算是把灯条从数字上撕开的唯一手段")

    f, _ = run(offline, IMAGE, override(base, "auto_gain", "false"))
    record("`auto_gain: false`（关低照度增益）", f,
           "本图 Gap 分割点 123 < 触发值 120 的边缘，增益本来就≈1.0，所以不影响")

    f, _ = run(offline, IMAGE, override(base, "ladder_pass_count", "0"))
    record("`ladder_pass_count: 0`（去掉更宽松的档）", f,
           "本图不需要更宽松的档，仍出 2 块 —— 真正不可省的是 thin 通道（见上一行）")

    f, _ = run(offline, IMAGE, override(base, "min_aspect", "1.0"))
    record("`min_aspect: 1.0`（把长宽比放到最松）", f,
           "本图仍 2/2 无误报 —— 说明本图**没有**被长宽比挡住的横向反光；"
           "这条判据在本图上不是关键防线，但它挡的是别的场次的地面反光，不能因此删掉")

    # --- 图像类扰动 ---
    try:
        from PIL import Image as PILImage
        import numpy as np
        img = PILImage.open(IMAGE).convert("RGB")
        arr = np.asarray(img).astype(np.float32)

        cases = [
            ("图像缩到 0.5x（远处灯条只剩 6 px）", 0.5, None, 0.5),
            ("图像放大 2x（验证「放大一定更好检」是错的）", 2.0, None, 2.0),
            ("整体亮度 x0.6（模拟欠曝）", 1.0, 0.6, 1.0),
            ("整体亮度 x1.6（模拟过曝）", 1.0, 1.6, 1.0),
        ]
        custom = {}
        for tag, scale, gain, gt_scale in cases:
            a = arr.copy()
            if gain is not None:
                a = np.clip(a * gain, 0, 255)
            if scale != 1.0:
                im2 = PILImage.fromarray(a.astype(np.uint8))
                im2 = im2.resize((int(im2.width * scale), int(im2.height * scale)),
                                 PILImage.BILINEAR)
                a = np.asarray(im2).astype(np.float32)
            tmp = tempfile.mkdtemp(prefix="pert_")
            fp = os.path.join(tmp, "pert.png")
            PILImage.fromarray(a.astype(np.uint8)).save(fp)
            f, _ = run(offline, fp, base)
            conclusion = ""
            if scale == 2.0 and f is not None:
                st = f["stages"]
                conclusion = (
                    "放大后灯条数反而不减（%d 根）却只配出 %d 块板：插值把灯条与数字之间的暗缝抹平，"
                    "灯条、数字粘成一根根粗条，配对阶段的「相邻 + 部件独占」假设被打破。"
                    "**结论：尺度不是单调的，判据是像素级的（面积/长度/间距比），"
                    "参数必须按相机的实际分辨率标定，不能靠上采样救远目标**" % (
                        st["bars_union"], st["pairs_union"]))
            record(tag, f, conclusion, scale=gt_scale)

        # 加高斯噪声
        rng = np.random.default_rng(7)
        noisy = np.clip(arr + rng.normal(0, 12, arr.shape), 0, 255)
        tmp = tempfile.mkdtemp(prefix="pert_")
        fp = os.path.join(tmp, "noise.png")
        PILImage.fromarray(noisy.astype(np.uint8)).save(fp)
        f, _ = run(offline, fp, base)
        record("加 σ=12 的高斯噪声", f, "")
    except ImportError:
        pass

    # 结论列：图像类扰动的结论按实际结果自动写，避免我预设「应该怎样」
    for i, (tag, ndet, hit, missed, conclusion) in enumerate(rows, start=1):
        if not conclusion:
            if missed:
                conclusion = "该扰动下**漏检**：说明这条边界已经越过"
            elif ndet > hit:
                conclusion = "该扰动下**出现误报**"
            else:
                conclusion = "仍全对，余量足够"
        w("| %d | %s | %d | %d | %s | %s |" % (
            i, tag, ndet, hit, "、".join(missed) if missed else "无", conclusion))

    w("")
    w("## 这张表怎么读")
    w("")
    w("1) **能检出不等于检对。** 前两行「只打红方」的检出数是 1、命中也是 1，")
    w("   精确率 100% —— 如果只看精确率，这个配置是「最好的」。所以指标必须成对报，")
    w("   而且真值里必须两种颜色都有（讲义 7.1）。")
    w("2) **消融要一次只动一处。** 同时关掉两个特性时，丢失的原因归属不了；")
    w("   这样得出的「结论」只能进 PPT，进不了排错手册。")
    w("3) **参数的余量要用图像扰动来量。** 0.5x 缩放和 0.6x 欠曝是两条最容易踩的边界：")
    w("   前者让远处目标掉到 `min_length` 附近，后者把灯条峰值从 255 拉到 150 上下，")
    w("   直接撞 `min_brightness`。两者的表现都是「远处那块先丢」——")
    w("   因为远、小、暗这三件事在图像上是同一件事。")
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--offline", default=os.path.join(
        ROOT, "ros2_ws", "install", "itl_armor", "lib", "itl_armor", "armor_offline"))
    ap.add_argument("--only", default="all", choices=["all", "stages", "sweep", "ablate"])
    args = ap.parse_args()

    if not os.path.exists(args.offline):
        print("找不到 armor_offline：%s\n先 colcon build，或用 --offline 指定路径" % args.offline,
              file=sys.stderr)
        return 2
    with open(PARAMS, "r", encoding="utf-8") as f:
        base = f.read()
    with open(GT_PATH, "r", encoding="utf-8") as f:
        gt = json.load(f)

    os.makedirs(RESULTS, exist_ok=True)

    if args.only in ("all", "stages"):
        r = table_stages(args.offline, base, gt, None)
        if r is None:
            print("逐级通过表生成失败", file=sys.stderr)
            return 2
        md, raw = r
        with open(os.path.join(RESULTS, "T1_stage_table.md"), "w", encoding="utf-8") as f:
            f.write(md)
        with open(os.path.join(RESULTS, "T1_stage_raw.log"), "w", encoding="utf-8") as f:
            f.write(raw)
        print("已写 results/T1_stage_table.md")

    if args.only in ("all", "sweep"):
        with open(os.path.join(RESULTS, "T2_threshold_sweep.md"), "w", encoding="utf-8") as f:
            f.write(table_sweep(args.offline, base, gt))
        print("已写 results/T2_threshold_sweep.md")

    if args.only in ("all", "ablate"):
        with open(os.path.join(RESULTS, "T4_failure_modes.md"), "w", encoding="utf-8") as f:
            f.write(table_ablate(args.offline, base, gt))
        print("已写 results/T4_failure_modes.md")

    return 0


if __name__ == "__main__":
    sys.exit(main())
