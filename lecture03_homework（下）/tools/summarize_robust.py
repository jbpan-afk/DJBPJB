#!/usr/bin/env python3
"""把 test_detector 的批量日志按「光照工况」分组统计：检出率 + 尺寸判对率。

为什么要单独一个脚本：鲁棒性不能用「一共 216 张，过了 195 张」来表述 ——
90% 的正确率可能来自「正常光照全对、逆光全错」，也可能来自「每档都掉一点」，
这两种情况的含义完全不同，改法也完全不同。必须按工况拆开看。

为什么要单独统计「尺寸判对率」：检出 ≠ 可用。大/小判错的板子交给下游，
会按错误的物理尺寸反解距离（错近一倍）。所以「检出了但判成 large」必须算失败，
不能混进「检出率」里报喜。

日志格式（test_detector 的 stdout）：
    == rb_dark_red_small_d30_yaw00.png  (1280x960)  阈值=...  灯条=2  装甲板=1  耗时=... ms
       #0  small   center=(640.0, 479.5)  angle=0.0°  间距=...  间距比=...  置信度=...

用法：
    summarize_robust.py <日志> [<日志> ...]
退出码：0 = 全部「检出且尺寸正确」；1 = 有失败。
"""
import re
import sys
from collections import OrderedDict

HEAD = re.compile(r"^== (rb_(\w+?)_(red|blue)_(small|large)_d(\d+)_yaw(\d+))\.png .*?装甲板=(\d+)")
DET = re.compile(r"^\s+#\d+\s+(small|large|unknown)\b")

# 顺序与 make_armor_targets::apply_light_preset 一致，表格才好对着代码看
LIGHT_ORDER = ["normal", "dark", "bright", "weak", "blur", "noisy", "glow", "clutter", "backlit"]


def main(paths):
    # light -> [样本, 检出, 检出且尺寸对, 尺寸判错, 多检]
    stat = OrderedDict((k, [0, 0, 0, 0, 0]) for k in LIGHT_ORDER)
    stat["<其它>"] = [0, 0, 0, 0, 0]

    for p in paths:
        cur = None      # (light, truth_size, index_in_stat)
        with open(p, encoding="utf-8", errors="replace") as f:
            for line in f:
                m = HEAD.match(line)
                if m:
                    light, truth = m.group(2), m.group(4)
                    n = int(m.group(7))
                    key = light if light in stat else "<其它>"
                    st = stat[key]
                    st[0] += 1
                    if n == 1:
                        st[1] += 1
                    elif n > 1:
                        st[4] += 1
                    cur = (key, truth)
                    continue
                d = DET.match(line)
                if d and cur is not None:
                    key, truth = cur
                    st = stat[key]
                    if d.group(1) == truth:
                        st[2] += 1
                    else:
                        st[3] += 1
                    cur = None

    print(f"{'光照工况':<10}{'样本':>6}{'检出':>6}{'检出率':>9}{'尺寸对':>8}{'尺寸对率':>10}{'多检':>6}")
    print("-" * 58)
    total = [0, 0, 0, 0, 0]
    for k, v in stat.items():
        if v[0] == 0:
            continue
        for i in range(5):
            total[i] += v[i]
        print(f"{k:<12}{v[0]:>6}{v[1]:>6}{100.0 * v[1] / v[0]:>8.1f}%"
              f"{v[2]:>8}{100.0 * v[2] / v[0]:>9.1f}%{v[4]:>6}")
    print("-" * 58)
    n = total[0]
    print(f"{'合计':<12}{n:>6}{total[1]:>6}{100.0 * total[1] / n:>8.1f}%"
          f"{total[2]:>8}{100.0 * total[2] / n:>9.1f}%{total[4]:>6}")
    return 0 if total[2] == n else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
