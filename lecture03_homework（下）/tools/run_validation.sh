#!/usr/bin/env bash
# 一键复现 results/ 下的全部验证日志。
# 为什么要有这个脚本：README 里引用的每个数字都必须能被别人重新跑出来，
# 否则就只是「我说它行」。跑完对比 results/*.log 即可核对。
#
# 七步各自回答一个不同的问题（缺一步就会有一类结论没依据）：
#   1  合成器自检        —— 测试素材自己是不是对的（素材错了，后面全白测）
#   2-3 几何矩阵 84 张   —— 距离 / yaw / 型号 / 颜色 变化下稳不稳
#   4  光照矩阵 216 张   —— 光照条件变差时稳不稳（这题的重点）
#   5  单帧性能          —— 改进的代价是多少毫秒
#   6  消融              —— 每一项改进各自贡献多少（不能只报「合计变好了」）
#   7  端到端            —— 节点真的把结构体发出去了吗（算法对 ≠ 接口对）
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$HERE/../ros2_ws"
RES="$HERE/../results"
MATRIX="${MATRIX:-/home/djb/WorkBuddy/RM/.buildtmp}"

# rosidl 在生成消息时会 import empy，而 empy 装在系统 python 3.10 里。
# 如果 PATH 上有别的 python3（比如某些工具自带的 3.13）就会报 No module named 'em'。
# 这一行只是让编译期能找到正确的 python，不影响运行。
export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

mkdir -p "$RES"

echo "==> 0/7 准备矩阵素材（几何 84 张 + 光照 216 张）"
if [ "${REGEN:-0}" = "1" ] || [ ! -f "$MATRIX/mred/scene_small_red_d10_yaw00.png" ]; then
  bash "$HERE/gen_matrix.sh" "$MATRIX"
else
  echo "    几何矩阵已有，跳过（强制重建用 REGEN=1）"
fi
if [ "${REGEN:-0}" = "1" ] || [ ! -f "$MATRIX/rred/rb_normal_red_small_d30_yaw00.png" ]; then
  bash "$HERE/gen_robust.sh" "$MATRIX"
else
  echo "    光照矩阵已有，跳过（强制重建用 REGEN=1）"
fi

echo "==> 1/7 合成器几何自检"
"$WS/build/itl_armor/make_armor_targets" --selftest > "$RES/01_selftest.log" 2>&1
grep -E "PASS|FAIL|自检通过" "$RES/01_selftest.log"

echo "==> 2/7 几何矩阵（红 42 张）"
# 输出目录用临时目录：84 张 1280x960 的标注图约 172 MB，全部留在 results/ 里没有意义。
# 结论在日志里（每张图都有一行「阈值/灯条/装甲板/间距比」），代表性标注图由
# tools/make_evidence.sh 单独产出。res 里只留日志，仓库才不会被图片撑爆。
MATRIX_OUT="${TMPDIR:-/tmp}/itl_matrix_out"
mkdir -p "$MATRIX_OUT"
"$WS/build/itl_armor/test_detector" "$MATRIX/mred" --color red \
  --out "$MATRIX_OUT" > "$RES/02_matrix_red.log" 2>&1
echo "    检出 $(grep -c '装甲板=1' "$RES/02_matrix_red.log") / 42"

echo "==> 3/7 几何矩阵（蓝 42 张）"
"$WS/build/itl_armor/test_detector" "$MATRIX/mblue" --color blue \
  --out "$MATRIX_OUT" > "$RES/03_matrix_blue.log" 2>&1
echo "    检出 $(grep -c '装甲板=1' "$RES/03_matrix_blue.log") / 42"

echo "==> 4/7 光照矩阵（216 张 = 9 光照 × 2 型号 × 3 距离 × 2 yaw × 2 颜色）"
"$WS/build/itl_armor/test_detector" "$MATRIX/rred" --color red \
  --out "$MATRIX_OUT" > "$RES/05_robust_red.log" 2>&1
"$WS/build/itl_armor/test_detector" "$MATRIX/rblue" --color blue \
  --out "$MATRIX_OUT" > "$RES/05_robust_blue.log" 2>&1
# 汇总脚本按「光照工况」拆开统计，并且**尺寸判错算失败** ——
# 检出 ≠ 可用：判错尺寸的板子交给下游会按错误物理尺寸反解距离（错近一倍）。
python3 "$HERE/summarize_robust.py" "$RES/05_robust_red.log" "$RES/05_robust_blue.log" \
  | tee "$RES/05_robust_summary.txt"
rc_robust=${PIPESTATUS[0]}

echo "==> 5/7 单帧性能基准（200 次）"
# 用 1.0 m 正对的小装甲板做基准：这是信号最强、最"理想"的工况，
# 量出来的数字与场景难度无关，反映的是算法本身的固定开销。
BENCH_IMG="$MATRIX/mred/scene_small_red_d10_yaw00.png"
if [ -f "$BENCH_IMG" ]; then
  "$WS/build/itl_armor/test_detector" "$BENCH_IMG" \
    --bench 200 --out "$RES/bench" > "$RES/04_bench.log" 2>&1
  grep "bench:" "$RES/04_bench.log"
else
  echo "    跳过：找不到 $BENCH_IMG（先跑 tools/gen_matrix.sh）"
fi

echo "==> 6/7 消融实验：每项改进单独关掉，看各自贡献"
# 为什么必须做：不加消融就可以说「我把检出率从 90% 提到 98%」，但说不出是哪一项做到的。
# 下一版改代码时就会不知道哪个能删、哪个碰不得。
: > "$RES/06_ablate.log"
for item in none gain ladder refine contrast; do
  if [ "$item" = "none" ]; then
    arg=""
  else
    arg="--ablate $item"
  fi
  # shellcheck disable=SC2086
  "$WS/build/itl_armor/test_detector" "$MATRIX/rred" --color red --out "$MATRIX_OUT" $arg \
    > "$RES/06_ablate_${item}.log" 2>&1
  det=$(grep -c '装甲板=1' "$RES/06_ablate_${item}.log")
  echo "    关掉 ${item}：检出 $det / 108" | tee -a "$RES/06_ablate.log"
done
python3 "$HERE/summarize_robust.py" "$RES"/06_ablate_*.log > "$RES/06_ablate_summary.txt" 2>&1

echo "==> 7/7 端到端：节点是否真的发布了观测结构体"
bash "$HERE/check_node_output.sh" | tee "$RES/07_node_output.log"
rc_node=${PIPESTATUS[0]}

echo
echo "---- 结论 ----"
[ "$rc_robust" -eq 0 ] && echo "光照矩阵：全部「检出且尺寸正确」" \
                       || echo "光照矩阵：有失败样本，见 $RES/05_robust_summary.txt"
[ "$rc_node" -eq 0 ] && echo "端到端：输出契约全部通过" || echo "端到端：契约校验失败"
echo "全部完成，日志在 $RES"
