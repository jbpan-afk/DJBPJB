#!/usr/bin/env bash
# 生成 84 张矩阵测试素材：2 颜色 × 2 尺寸 × 7 距离 × 3 yaw。
#
# 为什么不用 make_armor_targets --matrix：
# 那个选项只跑 yaw 固定 0° 的 28 张，而 yaw 是本周最关键的变量 ——
# large 装甲板的间距比下沿 2.85 就是被 yaw=30° 的透视压缩拉下来的。
# 不扫 yaw，就看不到这个现象，分界点也就无从校准。
#
# 用法：./gen_matrix.sh [输出根目录] [fc 路径]
set +u
OUT="${1:-/home/djb/WorkBuddy/RM/.buildtmp}"
HERE="$(cd "$(dirname "$0")" && pwd)"
BIN="$HERE/../ros2_ws/build/itl_armor/make_armor_targets"

if [ ! -x "$BIN" ]; then
  echo "找不到 $BIN，先在 ros2_ws 下 colcon build" >&2
  exit 1
fi

# 按颜色分目录：test_detector 的 --color 是整批生效的，混在一起会全废
for color in red blue; do
  dir="$OUT/m${color}"
  # 目录里残留上一轮的图会让后续统计和批测结果对不上，先只删本脚本自己产出的图。
  # 用通配删除而不是 rm -rf：只动 m_*.png / m_*.txt，不碰目录里的其他东西。
  rm -f "$dir"/m_*.png "$dir"/m_*.txt 2>/dev/null
  mkdir -p "$dir"
  n=0
  for size in small large; do
    for dist in 1 1.5 2 2.5 3 3.5 4; do
      for yaw in 0 15 30; do
        "$BIN" --scene "$dir" --color "$color" --size "$size" \
          --dist "$dist" --yaw "$yaw" > /dev/null 2>&1
        n=$((n + 1))
      done
    done
  done
  echo "$color: 生成 $n 张 -> $dir"
done

total=$(( $(ls "$OUT"/mred/*.png 2>/dev/null | wc -l) + $(ls "$OUT"/mblue/*.png 2>/dev/null | wc -l) ))
echo "共 $total 张 PNG（另有同名 .txt 真值）"
