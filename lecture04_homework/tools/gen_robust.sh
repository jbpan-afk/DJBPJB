#!/usr/bin/env bash
# 生成光照鲁棒性素材：9 种光照 × 2 颜色 × 2 型号 × 3 距离 × 2 yaw = 216 张。
#
# 与 gen_matrix.sh 的分工：
#   gen_matrix.sh  扫「距离 × yaw × 型号」—— 回答「几何变化下稳不稳」
#   gen_robust.sh  扫「光照 × 型号 × 距离 × yaw」—— 回答「成像条件变差时稳不稳」
# 两批都跑，才有资格说「识别在不同光照和距离角度下都可用」。
#
# 用法：./gen_robust.sh [输出根目录]
set +u
OUT="${1:-/home/djb/WorkBuddy/RM/.buildtmp}"
HERE="$(cd "$(dirname "$0")" && pwd)"
BIN="$HERE/../ros2_ws/build/itl_armor/make_armor_targets"

if [ ! -x "$BIN" ]; then
  echo "找不到 $BIN，先在 ros2_ws 下 colcon build" >&2
  exit 1
fi

# 按颜色分目录：test_detector 的 --color 对整批生效，红蓝混在一个目录里会全废。
for color in red blue; do
  dir="$OUT/r${color}"
  # 只删本脚本自己产出的 rb_*.png / rb_*.txt，不碰目录里的其他东西。
  rm -f "$dir"/rb_*.png "$dir"/rb_*.txt 2>/dev/null
  mkdir -p "$dir"
  "$BIN" --scene "$dir" --robust --color "$color" > /dev/null 2>&1
  echo "$color: 生成 $(ls "$dir"/rb_*.png 2>/dev/null | wc -l) 张 -> $dir"
done

total=$(( $(ls "$OUT"/rred/rb_*.png 2>/dev/null | wc -l) + $(ls "$OUT"/rblue/rb_*.png 2>/dev/null | wc -l) ))
echo "共 $total 张 PNG（另有同名 .txt 真值，含 light 字段）"
