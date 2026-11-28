#!/usr/bin/env bash
# 重新生成 results/evidence/ 下的四张对照图。
# 依赖：先跑 tools/gen_matrix.sh 生成素材，并且 ros2_ws 已编译。
#
# 为什么单独一个脚本：证据图必须和最终参数一致。改过阈值/分界点之后
# 如果忘了重画，README 里的图就和文字对不上了 —— 这种不一致比没有图更糟。
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$HERE/../ros2_ws"
RES="$HERE/../results"
MATRIX="${MATRIX:-/home/djb/WorkBuddy/RM/.buildtmp}"
PY="${PY:-/home/djb/.workbuddy/binaries/python/envs/default/bin/python}"
TMP="${TMP:-$MATRIX/_evidence_tmp}"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

BIN="$WS/build/itl_armor/test_detector"
[ -x "$BIN" ] || { echo "找不到 $BIN，先 colcon build" >&2; exit 1; }

mkdir -p "$RES/evidence/number" "$TMP"

# 前缀名:输出名:颜色:原图相对路径
CASES=(
  "scene_large_red_d10_yaw00:ev_large_d10:red:mred"
  "scene_small_red_d20_yaw15:ev_small_d20:red:mred"
  "scene_small_blue_d15_yaw30:ev_blue_d15:blue:mblue"
  "scene_large_red_d40_yaw30:ev_fail_d40:red:mred"
)

for item in "${CASES[@]}"; do
  IFS=':' read -r stem out color dir <<< "$item"
  src="$MATRIX/$dir/$stem.png"
  [ -f "$src" ] || { echo "缺少 $src，跳过"; continue; }

  "$BIN" "$src" --color "$color" --debug --out "$TMP" > /dev/null 2>&1
  "$PY" "$HERE/compose_evidence.py" "$TMP/$stem" "$src" "$RES/evidence/$out.png"
  cp "$TMP"/${stem}_number_*.png "$RES/evidence/number/" 2>/dev/null
done

echo "证据图已更新到 $RES/evidence/"
