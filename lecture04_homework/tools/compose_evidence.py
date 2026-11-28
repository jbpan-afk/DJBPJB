#!/usr/bin/env python3
"""把单张图检测过程拼成一张对照图：原图 → 通道差灰度 → 二值掩膜 → 检出标注。

为什么要拼：审查的人不需要在四个文件之间来回切，一眼能看出
「通道差里灯条亮 → 二值化后灯条完整 → 标注框套住了」这条链是不是每一步都对。
任一步出问题，拼图里立刻能定位到是哪一步坏的。

用法：
    compose_evidence.py <debug前缀> <原图> <输出路径>
其中 debug前缀 是 test_detector --debug 写出的文件前缀（不含 _gray_diff.png 等后缀）。
"""
import os
import sys

import cv2
import numpy as np

TARGET_H = 430


def label(img, text):
    """在顶部压一条标题栏。不写它，拼图里分不清哪张是哪张。"""
    bgr = img if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    h, w = bgr.shape[:2]
    bar_h = 30
    canvas = np.full((h + bar_h, w, 3), 255, np.uint8)
    canvas[bar_h:, :] = bgr
    cv2.putText(canvas, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.62,
                (20, 20, 20), 2, cv2.LINE_AA)
    return canvas


def fit(img):
    h, w = img.shape[:2]
    scale = TARGET_H / h if h else 1.0
    return cv2.resize(img, (max(1, int(w * scale)), TARGET_H), interpolation=cv2.INTER_AREA)


def main(prefix, src, out):
    raw = cv2.imread(src)
    if raw is None:
        print(f"读不到原图：{src}", file=sys.stderr)
        return 1

    tiles = [label(raw, "① 原图")]
    for suffix, title in [("_gray_diff.png", "② 通道差灰度（灯条亮）"),
                          ("_binary.png", "③ 二值掩膜"),
                          ("_annotated.png", "④ 检出结果")]:
        img = cv2.imread(prefix + suffix, cv2.IMREAD_UNCHANGED)
        if img is not None:
            tiles.append(label(img, title))
        else:
            print(f"缺少 {prefix + suffix}，跳过该块", file=sys.stderr)

    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    cv2.imwrite(out, cv2.hconcat([fit(t) for t in tiles]))
    print(f"已生成 {out}")
    return 0


if __name__ == "__main__":
    if len(sys.argv) < 4:
        print("用法: compose_evidence.py <debug前缀> <原图> <输出路径>", file=sys.stderr)
        sys.exit(2)
    sys.exit(main(sys.argv[1], sys.argv[2], sys.argv[3]))
