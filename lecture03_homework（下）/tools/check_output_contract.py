#!/usr/bin/env python3
"""校验检测节点真的把「约定好的输出结构体」发布出来了。

为什么需要这个脚本：README 里可以写「四角点顺序固定为 TL/TR/BR/BL」，
但这句话本身无法被验证 —— 图上看一眼觉得角点在板子四个角上，就通过了。
而角点顺序错一格（TL/TR/BL/BR）在图上**看不出来**：四个点还是那四个点，
画出来的四边形形状一样，只有把它交给 PnP 解位姿时才会算出镜面翻转的位姿。
所以顺序必须用代码断言，不能靠肉眼。

检查项（每一条都对应一条契约）：
  1) 消息类型与字段齐全
  2) 四角点满足 TL/TR/BR/BL 的几何关系（上边两点 y 相近、左边两点 x 相近、上边在上边）
  3) 顺时针绕行（有向面积符号正确，不能是镜像）
  4) color / size_class 与真值一致
  5) 置信度在 [0,1]，且等于五项证据的加权和（权重从 --weights 传入，默认与
     DetectorParams 一致）—— 「置信度」如果和证据对不上，那它就是一个凭空的数
  6) 灯条角点包含在整板角点构成的四边形内（左灯条靠左、右灯条靠右）

用法：
    check_output_contract.py <echo.yaml> --color red --size small
退出码：0 = 全部通过；1 = 有断言失败。
"""
import argparse
import re
import sys

DEFAULT_WEIGHTS = [0.30, 0.30, 0.15, 0.10, 0.15]

COLOR_ID = {"unknown": 0, "red": 1, "blue": 2}
SIZE_ID = {"unknown": 0, "small": 1, "large": 2}


def fail(msg, problems):
    problems.append(msg)
    print(f"  [FAIL] {msg}")


def ok(msg):
    print(f"  [ OK ] {msg}")


def parse_first_armor(text):
    """从 `ros2 topic echo` 的 YAML 里取出第一块装甲板的字段。

    不引入 yaml 依赖（现场机器上不一定有 pyyaml），用极简的状态机解析 ——
    这份 YAML 的结构是固定的（armors 是列表，每项是一层缩进的字典），
    只需要区分四种行：`键:` 开头一个列表 / `键: 标量` / `- x: ..` + `  y: ..` 点 /
    `- 标量` 列表元素。
    """
    armor = {}
    in_armors = False
    cur_key = None
    i = 0
    lines = text.splitlines()
    while i < len(lines):
        line = lines[i]
        if line.startswith("armors:"):
            in_armors = True
            cur_key = None
            i += 1
            continue
        if not in_armors:
            i += 1
            continue
        # 顶格的非空行 = 离开 armors 段
        if line and not line.startswith((" ", "-")):
            break

        m = re.match(r"^  (\w+):\s*$", line)          # 键: 列表/嵌套
        if m:
            cur_key = m.group(1)
            armor[cur_key] = []
            i += 1
            continue
        m = re.match(r"^  (\w+): (\S+)$", line)       # 键: 标量
        if m:
            cur_key = m.group(1)
            armor[cur_key] = m.group(2)
            i += 1
            continue
        m = re.match(r"^  - x: (\S+)$", line)         # 点：x 行 + 紧邻的 y 行
        if m and isinstance(armor.get(cur_key), list):
            x = float(m.group(1))
            y = 0.0
            if i + 1 < len(lines):
                my = re.match(r"^    y: (\S+)$", lines[i + 1])
                if my:
                    y = float(my.group(1))
                    i += 1
            armor[cur_key].append((x, y))
            i += 1
            continue
        m = re.match(r"^  - (\S+)$", line)            # 标量列表（evidence）
        if m and isinstance(armor.get(cur_key), list):
            try:
                armor[cur_key].append(float(m.group(1)))
            except ValueError:
                armor[cur_key].append(m.group(1))
            i += 1
            continue
        i += 1

    # 顶层标量（light_bar_count / threshold_used / passes_run / gain / detect_ms）
    for line in lines:
        m = re.match(r"^(\w+): (\S+)$", line)
        if m:
            armor.setdefault(m.group(1), m.group(2))
    return armor


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("yaml_file")
    ap.add_argument("--color", choices=["red", "blue"], required=True)
    ap.add_argument("--size", choices=["small", "large"], required=True)
    ap.add_argument("--min-confidence", type=float, default=0.5)
    ap.add_argument("--weights", type=float, nargs=5, default=DEFAULT_WEIGHTS,
                    help="五项证据的权重，默认与 DetectorParams 一致")
    args = ap.parse_args()

    text = open(args.yaml_file, encoding="utf-8", errors="replace").read()
    problems = []

    print("== 输出契约校验 ==")
    if "armors:" not in text:
        fail("消息里没有 armors 字段（话题类型不对，或这一帧完全没检出）", problems)
        return 1

    a = parse_first_armor(text)
    quad = a.get("corners") or []
    if len(quad) != 4:
        fail(f"corners 应有 4 个点，实际 {len(quad)} 个", problems)
        return 1
    ok(f"corners 有 4 个点：{quad}")

    # ---- 2) TL/TR/BR/BL 的几何关系 ----
    (tl, tr, br, bl) = quad
    h = abs(br[1] - tl[1]) + 1e-6      # 板高，用来做相对容差
    if abs(tl[1] - tr[1]) / h > 0.15:
        fail(f"TL 与 TR 不在同一水平线上（Δy={abs(tl[1] - tr[1]):.1f}）", problems)
    else:
        ok("TL/TR 构成上边（y 相近）")
    if abs(bl[1] - br[1]) / h > 0.15:
        fail(f"BL 与 BR 不在同一水平线上（Δy={abs(bl[1] - br[1]):.1f}）", problems)
    else:
        ok("BL/BR 构成下边（y 相近）")
    if abs(tl[0] - bl[0]) / h > 0.15 or abs(tr[0] - br[0]) / h > 0.15:
        fail("TL/BL 或 TR/BR 的 x 不接近（左右两条边没对齐）", problems)
    else:
        ok("TL/BL 构成左边、TR/BR 构成右边")
    if not (tl[1] < bl[1] and tr[1] < br[1]):
        fail("上边不在下边之上（y 轴方向搞反了）", problems)
    else:
        ok("上边在上、下边在下")

    # ---- 3) 顺时针（图像坐标 y 向下时，TL→TR→BR→BL 的有向面积为正）----
    # 四个相邻三元组的叉积之和等于 4A（每个顶点贡献一个三角形，四边形被算了四遍），
    # 除以 2 换算成大家熟悉的 2A 再打印 —— 面板上写错单位，读的人就得自己换算一次。
    area4 = sum(cross(quad[i], quad[(i + 1) % 4], quad[(i + 2) % 4]) for i in range(4))
    if area4 <= 0:
        fail(f"角点不是顺时针绕行（有向面积 ≤ 0，可能是镜像顺序）", problems)
    else:
        ok(f"角点顺时针绕行（2A={area4 / 2.0:.1f} > 0）")

    # ---- 4) 颜色 / 尺寸 ----
    color = int(a.get("color", -1))
    if color != COLOR_ID[args.color]:
        fail(f"color={color}，真值是 {args.color}({COLOR_ID[args.color]})", problems)
    else:
        ok(f"color={color}（{args.color}）")
    size = int(a.get("size_class", -1))
    if size != SIZE_ID[args.size]:
        fail(f"size_class={size}，真值是 {args.size}({SIZE_ID[args.size]})", problems)
    else:
        ok(f"size_class={size}（{args.size}）")

    # ---- 5) 置信度与证据自洽 ----
    conf = float(a.get("confidence", -1.0))
    if not 0.0 <= conf <= 1.0:
        fail(f"confidence={conf} 不在 [0,1]", problems)
    if conf < args.min_confidence:
        fail(f"confidence={conf:.3f} 低于下限 {args.min_confidence}", problems)
    ev_raw = a.get("evidence")
    if isinstance(ev_raw, str):        # 单行写法，没解析出列表
        ev = []
    else:
        ev = [float(x) for x in (ev_raw or [])]
    if len(ev) != 5:
        fail(f"evidence 应有 5 个分量，实际 {len(ev)}", problems)
    else:
        expect = sum(w * e for w, e in zip(args.weights, ev))
        if abs(expect - conf) > 0.02:
            fail(f"confidence={conf:.3f} 与证据加权和 {expect:.3f} 不一致（差 "
                 f"{abs(expect - conf):.3f}）", problems)
        else:
            ok(f"confidence={conf:.3f} = 证据加权和 {expect:.3f}（五项 {ev}）")

    # ---- 6) 灯条角点相对整板的左右关系 ----
    left = a.get("left_bar_corners") or []
    right = a.get("right_bar_corners") or []
    if len(left) != 4 or len(right) != 4:
        fail("left/right_bar_corners 不是各 4 个点", problems)
    else:
        lx = sum(p[0] for p in left) / 4.0
        rx = sum(p[0] for p in right) / 4.0
        cx = (tl[0] + tr[0] + br[0] + bl[0]) / 4.0
        if not (lx < cx < rx):
            fail(f"灯条左右关系不对：左灯条 x={lx:.1f}、中心 x={cx:.1f}、"
                 f"右灯条 x={rx:.1f}", problems)
        else:
            ok(f"左灯条 x={lx:.1f} < 中心 x={cx:.1f} < 右灯条 x={rx:.1f}")

    print()
    if problems:
        print(f"结果：{len(problems)} 项不通过")
        return 1
    print("结果：全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
