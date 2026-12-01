#!/usr/bin/env python3
"""把 armor_offline 的 JSON 输出与人工真值 data/gt.json 对上，算检出指标与角点误差。

为什么要有这个脚本（而不是「肉眼看标注图挺准」）：
讲义 7.2.2 要求四角点按 0～3 严格编号画出来，7.2.3 要求逐级通过表里带真目标数。
「编号对不对、角点贴不贴」必须是一个数，否则改一次参数就得重新人眼数一遍，
而且数不出「上一版和这一版的差别」。

判对规则（写死在代码里，不允许调参去凑）：
  1) 颜色必须一致（red/blue）。颜色错了就是检错了板，不能算命中。
  2) 匹配按四边形 IoU 从大到小贪心一对一：一个真值只能被一个检出认领，
     一个检出也只能认领一个真值 —— 否则「同一块板检出两次」会被算成两个 TP。
  3) IoU >= --min-iou（默认 0.30）才算命中。0.30 是讲义里 NMS 用的同一个量级：
     两个框 IoU 超过 0.3 就算「同一块板」，那反过来「同一个真值」也该按同一把尺子判。
  4) 尺寸类别（大/小）单独统计，不计入 P/R —— 它是分类问题，不是检出问题。

用法：
  tools/evaluate.py --det results/offline_01.json --gt data/gt.json [--out 表格.md]
退出码：0 = 全部命中且无误报；1 = 有漏检/误报/角点超差；2 = 输入有问题。
"""
import argparse
import json
import math
import os
import sys


# ---------------------------------------------------------------------------
# 几何：四边形 IoU
# ---------------------------------------------------------------------------
def signed_area(poly):
    s = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def ensure_ccw(poly):
    return poly if signed_area(poly) > 0 else list(reversed(poly))


def clip_half_plane(poly, a, b):
    """保留有向直线 a→b 左侧的部分（Sutherland–Hodgman 的一步）。"""
    if not poly:
        return []
    out = []
    n = len(poly)
    for i in range(n):
        cur = poly[i]
        nxt = poly[(i + 1) % n]

        def side(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])

        sc, sn = side(cur), side(nxt)
        if sc >= 0:
            out.append(cur)
        if (sc > 0 and sn < 0) or (sc < 0 and sn > 0):
            t = sc / (sc - sn)
            out.append((cur[0] + t * (nxt[0] - cur[0]), cur[1] + t * (nxt[1] - cur[1])))
    return out


def quad_iou(p, q):
    """两个凸四边形（4 点，同序）的交并比。"""
    p = ensure_ccw([tuple(v) for v in p])
    q = ensure_ccw([tuple(v) for v in q])
    inter = p
    for i in range(len(q)):
        if not inter:
            return 0.0
        inter = clip_half_plane(inter, q[i], q[(i + 1) % len(q)])
    ai = abs(signed_area(inter)) if len(inter) >= 3 else 0.0
    au = abs(signed_area(p)) + abs(signed_area(q)) - ai
    return ai / au if au > 0 else 0.0


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def center_of(corners):
    return (sum(c[0] for c in corners) / 4.0, sum(c[1] for c in corners) / 4.0)


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="离线检测结果 vs 人工真值：P/R + 角点误差")
    ap.add_argument("--det", required=True, help="armor_offline --json 产出的文件")
    ap.add_argument("--gt", required=True, help="人工真值 data/gt.json")
    ap.add_argument("--out", default="", help="把 markdown 表格写到这里（同时打印到标准输出）")
    ap.add_argument("--min-iou", type=float, default=0.30, help="判命中所需的最小四边形 IoU")
    args = ap.parse_args()

    try:
        with open(args.det, "r", encoding="utf-8") as f:
            det = json.load(f)
        with open(args.gt, "r", encoding="utf-8") as f:
            gt = json.load(f)
    except (OSError, ValueError) as e:
        print("读不了输入：%s" % e, file=sys.stderr)
        return 2

    # armor_offline 的 JSON 顶层是 {"frames": [...]} 或直接一个 list，两种都接受。
    frames = det.get("frames", det) if isinstance(det, dict) else det
    if not frames:
        print("检测结果里没有帧", file=sys.stderr)
        return 2
    frame = frames[0]

    gt_targets = gt["targets"]
    dets = frame.get("armors", [])

    # ---- 一对一贪心匹配（按 IoU 降序）----
    cand = []
    for gi, g in enumerate(gt_targets):
        for di, d in enumerate(dets):
            if d["color"] != g["color"]:
                continue
            iou = quad_iou(g["corners"], d["corners"])
            if iou > 0:
                cand.append((iou, gi, di))
    cand.sort(reverse=True)

    used_g, used_d = set(), set()
    matches = {}
    for iou, gi, di in cand:
        if gi in used_g or di in used_d:
            continue
        if iou < args.min_iou:
            continue
        used_g.add(gi)
        used_d.add(di)
        matches[gi] = (di, iou)

    tp = len(matches)
    fn = len(gt_targets) - tp
    fp = len(dets) - tp
    prec = tp / (tp + fp) if tp + fp else 0.0
    rec = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * prec * rec / (prec + rec) if prec + rec else 0.0

    lines = []
    w = lines.append
    w("### 检出指标（真值 %d 块，检出 %d 块，IoU 门槛 %.2f）\n" % (len(gt_targets), len(dets), args.min_iou))
    w("| 真值 | 颜色 | 尺寸 | 结果 | IoU | 中心误差(px) | 角点误差 0/1/2/3 (px) | 最大角点误差 | 尺寸判对 |")
    w("|---|---|---|---|---|---|---|---|---|")

    tol = gt.get("tolerance_px", 5.0)
    worst_corner = 0.0
    size_wrong = 0
    for gi, g in enumerate(gt_targets):
        gname = g.get("id", "gt%d" % gi)
        if gi not in matches:
            w("| %s | %s | %s | **漏检** | – | – | – | – | – |" % (gname, g["color"], g["size"]))
            continue
        di, iou = matches[gi]
        d = dets[di]
        cg, cd = center_of(g["corners"]), center_of(d["corners"])
        cdist = dist(cg, cd)
        cerr = [dist(gp, dp) for gp, dp in zip(g["corners"], d["corners"])]
        worst = max(cerr)
        worst_corner = max(worst_corner, worst)
        ok_size = (d["size"] == g["size"])
        if not ok_size:
            size_wrong += 1
        w("| %s | %s | %s | 命中 | %.2f | %.1f | %s | %.1f | %s |" % (
            gname, g["color"], g["size"], iou, cdist,
            " / ".join("%.1f" % e for e in cerr), worst,
            "是" if ok_size else "**否(%s)**" % d["size"]))

    for di, d in enumerate(dets):
        if di in used_d:
            continue
        c = center_of(d["corners"])
        w("| 误报 #%d | %s | %s | **误报** | – | 中心 (%.0f, %.0f) | – | – | – |" % (
            di, d["color"], d["size"], c[0], c[1]))

    w("")
    w("| 指标 | 值 |")
    w("|---|---|")
    w("| 精确率 P | %.3f（%d 命中 / %d 检出） |" % (prec, tp, len(dets)))
    w("| 召回率 R | %.3f（%d 命中 / %d 真值） |" % (rec, tp, len(gt_targets)))
    w("| F1 | %.3f |" % f1)
    w("| 最大角点误差 | %.1f px（容差 %.1f px） |" % (worst_corner, tol))
    w("| 尺寸类别判错 | %d 块 |" % size_wrong)
    w("| 单帧耗时 | %.2f ms |" % frame.get("detect_ms", -1))
    w("")

    text = "\n".join(lines)
    print(text)
    if args.out:
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        print("已写入 %s" % args.out)

    bad = (fn > 0 or fp > 0 or worst_corner > tol)
    if bad:
        print("判定：不通过（漏检 %d / 误报 %d / 角点最大误差 %.1f px）" % (fn, fp, worst_corner),
              file=sys.stderr)
        return 1
    print("判定：通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
