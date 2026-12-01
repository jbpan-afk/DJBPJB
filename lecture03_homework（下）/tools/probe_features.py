#!/usr/bin/env python3
"""在这张离线原图上量「特征分布」——讲义 7.2.4 要的阈值扫描 / 特征分布 / 失效枚举里的前两项。

为什么单独写一个脚本，而不是把这些数打印在检测程序里：
这些数要在**改算法之前**就有，它回答的是「为什么这么设计」，不是「算法跑出什么结果」。
检测程序打印的是检测结果；本脚本打印的是图像的统计事实（亮度分位、通道差分位、
地面反光占多少像素、白芯的通道差掉到多少）。把两者分开，才能证明「设计依据来自图像」，
而不是「设计依据来自算法自己的输出」。

它做四件事：
  1) 复核真值：用像素重新量每根灯条的包围框，与 data/gt.json 的角点对差。
     （真值是人工量的，但必须可重算 —— 否则过两天谁也不知道那几个数怎么来的。）
  2) 全局亮度分布：V 的分位数 + 各阈值下的前景像素数 + 其中落在真值框外的「背景亮点」数。
     这一栏就是 min_brightness 取 200 的直接依据。
  3) 三区特征分布：灯条区（信号）/ 内部图案区（末级证据）/ 周围环（背景）。
     分别给 V 与 R−B、B−R 的分位数，用来解释「分割用亮度、分类用通道差」。
  4) 横穿红板的像素剖面：逐列列出 V、R−B、B−R，直接看到「白芯过曝 → 通道差掉到个位数」
     （讲义 2.3 的空心轮廓问题），这是必须分两步做特征的原始证据。

依赖 numpy + Pillow（本机在 /usr/bin/python3 里，不用 pip 装）：
  /usr/bin/python3 tools/probe_features.py
不能直接 `python3`：PATH 上的 python3 是 3.13，没有这两个包。
"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image
from scipy import ndimage


def pct(a, q):
    return float(np.percentile(a, q)) if a.size else float("nan")


def fmt_row(name, vals, unit=""):
    return "| %s | %s |" % (name, " / ".join("%.1f%s" % (v, unit) for v in vals))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default="data/offline_01.png")
    ap.add_argument("--gt", default="data/gt.json")
    ap.add_argument("--out", default="results/T3_feature_dist.md")
    args = ap.parse_args()

    im = np.asarray(Image.open(args.image).convert("RGB")).astype(np.int16)  # PIL 给 RGB
    B, G, R = im[:, :, 2], im[:, :, 1], im[:, :, 0]                          # 转成 OpenCV 的 BGR
    V = im.max(2)                                                            # 亮度特征
    RB = R - B
    BR = B - R
    H, W = V.shape

    with open(args.gt, "r", encoding="utf-8") as f:
        gt = json.load(f)

    out = []
    w = out.append

    w("# 特征分布与阈值依据（`%s`，%dx%d）" % (os.path.basename(args.image), W, H))
    w("")
    w("由 `tools/probe_features.py` 生成，纯统计，不经过检测算法。")
    w("亮度特征 V = max(B,G,R)；通道差 R−B / B−R 只用来**分类颜色**，不参与分割。")
    w("")

    # ------------------------------------------------------------------
    # 1. 真值复核
    # ------------------------------------------------------------------
    w("## 1. 真值复核：用像素重新量灯条框")
    w("")
    w("在每根灯条自己的小窗口内取 V ≥ 200 的像素包围框；装甲板四角点 = 两根灯条包围框的并集外角。")
    w("")
    w("| 目标 | 量出来的两根灯条 (x0..x1, y0..y1) | 与 gt.json 角点的最大差 (px) |")
    w("|---|---|---|")

    def bar_box(x0, x1, y0, y1, thr=200):
        m = V[y0:y1, x0:x1] >= thr
        ys, xs = np.nonzero(m)
        if xs.size == 0:
            return None
        return (x0 + xs.min(), y0 + ys.min(), x0 + xs.max(), y0 + ys.max())

    # 每根灯条的搜索窗口（人工给出、只含该灯条，避免被旁边的反光污染）
    windows = {
        # 窗口要「只含该灯条」：右边界卡在数字左缘之前，否则数字的笔画会被算进灯条包围框
        "red": [(280, 302, 110, 170), (348, 368, 110, 170)],
        "blue": [(586, 600, 85, 112), (617, 632, 85, 112)],
    }
    for t in gt["targets"]:
        boxes = [bar_box(*win) for win in windows[t["color"]]]
        if any(b is None for b in boxes):
            w("| %s | 窗口里没有 V≥200 的像素 | – |" % t["id"])
            continue
        union = (min(b[0] for b in boxes), min(b[1] for b in boxes),
                 max(b[2] for b in boxes), max(b[3] for b in boxes))
        quad = [[union[0], union[1]], [union[2], union[1]],
                [union[2], union[3]], [union[0], union[3]]]
        dmax = max(abs(a - b) for p, q in zip(quad, t["corners"]) for a, b in zip(p, q))
        w("| %s | %s | %.0f |" % (
            t["id"],
            " / ".join("x%d..%d, y%d..%d" % (b[0], b[2], b[1], b[3]) for b in boxes),
            dmax))
    w("")

    # ------------------------------------------------------------------
    # 2. 全局亮度分布 + 地板取值依据
    # ------------------------------------------------------------------
    w("## 2. 全局亮度分布，以及 `min_brightness = 200` 的依据")
    w("")
    w("| V 的统计量 | 值 |")
    w("|---|---|")
    w("| 均值 | %.1f |" % V.mean())
    w("| 50 / 90 / 99 / 99.9 分位 | %.0f / %.0f / %.0f / %.0f |" % (
        pct(V, 50), pct(V, 90), pct(V, 99), pct(V, 99.9)))
    w("| 最大值 | %d |" % V.max())
    w("")

    # 真值框外 = 背景（严格说框内也有背景，但按框判已经足够说明「噪声有多亮」）
    inside = np.zeros_like(V, dtype=bool)
    for t in gt["targets"]:
        xs = [int(c[0]) for c in t["corners"]]
        ys = [int(c[1]) for c in t["corners"]]
        inside[min(ys):max(ys) + 1, min(xs):max(xs) + 1] = True

    w("地板刻度扫描：把二进制掩膜门槛从低往高抬，前景像素数怎么掉、掉的是信号还是噪声。")
    w("")
    w("| 阈值 t | 前景像素 V≥t | 占全图 | 其中落在真值框内 | 真值框外（噪声） | 噪声占前景 |")
    w("|---|---|---|---|---|---|")
    for t in range(120, 256, 10):
        m = V >= t
        n = int(m.sum())
        ni = int((m & inside).sum())
        no = n - ni
        w("| %d | %d | %.2f%% | %d | %d | %.0f%% |" % (
            t, n, 100.0 * n / V.size, ni, no, 100.0 * no / n if n else 0.0))
    w("")
    w("**先说实话：抬地板并不能把噪声总量消灭。** 从 120 抬到 200，噪声从 7049 px 掉到 2902 px，")
    w("仍然有几千个亮像素 —— 地面红光反光和场地灯柱本身的亮度就不低（见第 3 节的背景分位）。")
    w("所以「把地板抬高是为了少捡噪声」这个说法站不住。真正的原因在下面这张表里。")
    w("")

    # ------------------------------------------------------------------
    # 2b. 连通域：为什么单纯抬阈值不够，还需要竖直开运算
    # ------------------------------------------------------------------
    w("## 2b. 远处那根 13 px 灯条到底被什么吃掉：连通域实测")
    w("")
    w("取**包含蓝方左灯条上端那一点**的连通域（8 连通），量包围框与长边/短边比。")
    w("「灯条本身」应该是一根细长竖条；一旦它和邻居粘在一起，包围框就变成一个方块，")
    w("长宽比掉到 1 附近，形状判据（`min_aspect = 1.8`）会把它拒掉 —— 而它明明是真的灯条。")
    w("")
    w("| 阈值 t | 原始掩膜：包围框 / 长宽比 | 竖直开运算 1x5 后：包围框 / 长宽比 | 结论 |")
    w("|---|---|---|---|")
    probe_pt = None
    for t in gt["targets"]:
        if t["color"] == "blue":
            cs = t["corners"]
            probe_pt = (int(min(c[1] for c in cs)) + 3, int(min(c[0] for c in cs)) + 4)

    def blob_at(mask, pt):
        lab, _ = ndimage.label(mask, structure=np.ones((3, 3), dtype=int))
        lid = lab[pt]
        if lid == 0:
            return None
        ys, xs = np.nonzero(lab == lid)
        bw, bh = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        return bw, bh, xs.size

    for t in range(170, 241, 10):
        raw = blob_at(V >= t, probe_pt)
        opn = blob_at(ndimage.binary_opening(V >= t, structure=np.ones((5, 1), dtype=bool)),
                      probe_pt)
        if raw is None:
            w("| %d | 不在前景 | – | 灯条自己都没过阈值 |" % t)
            continue
        rr = max(raw[0], raw[1]) / max(1, min(raw[0], raw[1]))
        if opn is None:
            oc, orr = "被开运算削光", 0.0
        else:
            oc = "%dx%d / %.2f" % (opn[0], opn[1], max(opn[0], opn[1]) / max(1, min(opn[0], opn[1])))
            orr = max(opn[0], opn[1]) / max(1, min(opn[0], opn[1]))
        verdict = "开运算后恢复成细条" if orr >= 1.8 else "两种通道都不够细"
        w("| %d | %dx%d / %.2f | %s | %s |" % (t, raw[0], raw[1], rr, oc, verdict))
    w("")
    w("三件事：")
    w("1) 原始掩膜里这根灯条从来不是细长的（比值 1.0～1.3），因为它**贴在数字「2」上**。")
    w("   阈值无论怎么抬都拆不开它们 —— 灯条和数字都是 255，没有亮度差可切。")
    w("2) 竖直开运算 1x5 能拆开：数字的笔画竖直方向比 5 px 薄，被削掉；灯条整根 13 px 高，活下来。")
    w("   这就是 `morph_variants`（solid + thin 双通道）存在的理由 —— 不是「多跑一遍更保险」，")
    w("   是**两种形态学各自解决一种粘连**：solid 接断（灯条被暗缝劈开），thin 断粘（灯条被数字粘住）。")
    w("3) 所以才需要「多档阈值 + 双通道取并集」：单档单通道一定有一种工况会漏。")
    w("")

    # ------------------------------------------------------------------
    # 3. 三区特征分布
    # ------------------------------------------------------------------
    w("## 3. 灯条区 / 内部图案区 / 周围背景：为什么分割用 V、分类用通道差")
    w("")
    w("| 区域 | V 的 50/90/99 分位 | R−B 的 50/90/99 分位 | B−R 的 50/90/99 分位 |")
    w("|---|---|---|---|")
    regions = []
    for t in gt["targets"]:
        cs = t["corners"]
        x0, x1 = int(min(c[0] for c in cs)), int(max(c[0] for c in cs))
        y0, y1 = int(min(c[1] for c in cs)), int(max(c[1] for c in cs))
        # 灯条区 = 装甲板左右各 12% 宽的两条竖带
        bw = max(2, int(0.12 * (x1 - x0)))
        left = (slice(y0, y1 + 1), slice(x0, x0 + bw))
        right = (slice(y0, y1 + 1), slice(x1 - bw + 1, x1 + 1))
        # 内部图案区 = 中间 50% 宽
        iw = int(0.25 * (x1 - x0))
        inner = (slice(y0, y1 + 1), slice(x0 + iw, x1 - iw + 1))
        # 周围环 = 框外扩 6 px 再减掉框
        pad = 6
        ring = (slice(max(0, y0 - pad), min(H, y1 + pad + 1)),
                slice(max(0, x0 - pad), min(W, x1 + pad + 1)))
        rv = V[ring]
        mask = np.ones_like(rv, dtype=bool)
        mask[y0 - max(0, y0 - pad):y1 - max(0, y0 - pad) + 1,
             x0 - max(0, x0 - pad):x1 - max(0, x0 - pad) + 1] = False
        for name, sl in (("灯条", left), ("灯条", right), ("内部图案", inner)):
            regions.append(("%s %s" % (t["id"], name), sl))
        regions.append(("%s 周围背景" % t["id"], None, rv[mask]))

    for item in regions:
        if len(item) == 2:
            name, sl = item
            v, rb, br = V[sl], RB[sl], BR[sl]
        else:
            name, _, v = item
            # 背景环没法直接取 RB/BR，用整图同位置的近似：这里只报 V
            rb = br = np.array([])
        if rb.size:
            w("| %s | %s | %s | %s |" % (
                name,
                " / ".join("%.0f" % pct(v, q) for q in (50, 90, 99)),
                " / ".join("%.0f" % pct(rb, q) for q in (50, 90, 99)),
                " / ".join("%.0f" % pct(br, q) for q in (50, 90, 99))))
        else:
            w("| %s | %s | – | – |" % (
                name, " / ".join("%.0f" % pct(v, q) for q in (50, 90, 99))))
    w("")
    w("两张表放在一起就能看出分工：**灯条区的 V 中位数在 230～246，周围背景中位数只有 36～94，")
    w("所以分割用 V 就够了**（背景的高分位是场地反光，靠第 2 节的噪声列和后面的形状判据收拾）。")
    w("而同一个 V=255 的白芯，在红板上 R−B 中位数 47、在蓝板上 B−R 中位数 112～114 ——")
    w("颜色必须在分割之后单独测，不能用「哪个通道亮」当作颜色判据。")
    w("")

    # ------------------------------------------------------------------
    # 4. 横穿红板的像素剖面
    # ------------------------------------------------------------------
    tgt = gt["targets"][0]
    cs = tgt["corners"]
    y0, y1 = int(min(c[1] for c in cs)), int(max(c[1] for c in cs))
    x0, x1 = int(min(c[0] for c in cs)), int(max(c[0] for c in cs))
    yc = (y0 + y1) // 2
    w("## 4. 横穿红方装甲板的像素剖面（y = %d）" % yc)
    w("")
    w("这张表是「为什么不能只用通道差做分割」的原始证据：过曝白芯的 R−B 只有个位数，")
    w("通道差在灯条上呈现**空心轮廓**（讲义 2.3）。如果拿 R−B 去做阈值，灯条会碎成两片。")
    w("")
    w("| x | V | R−B | B−R | 备注 |")
    w("|---|---|---|---|---|")
    for x in range(x0 - 4, x1 + 5):
        note = ""
        v_here = int(V[yc, x])
        rb_here = int(RB[yc, x])
        if v_here >= 250 and abs(rb_here) <= 25:
            note = "过曝白芯 → 通道差≈0"
        elif v_here >= 150 and rb_here >= 60:
            note = "**灯条红边 → 通道差最大**"
        elif v_here >= 150:
            note = "亮区"
        w("| %d | %d | %d | %d | %s |" % (x, v_here, rb_here, BR[yc, x], note))
    w("")

    text = "\n".join(out) + "\n"
    print(text)
    if args.out:
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text)
        print("已写入 %s" % args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
