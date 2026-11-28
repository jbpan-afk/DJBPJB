#!/usr/bin/env bash
# 端到端验证：真的把节点跑起来，从话题上抓一条消息，逐条检查输出契约。
#
# 为什么不能只靠 test_detector：test_detector 验证的是「算法库算得对」，
# 而作业要求的是「检测节点输出一个结构体」。这两件事之间还有一整段可以出错的路：
#   结构体 → 消息（字段漏填、枚举编号搞错）、消息 → DDS（QoS 不匹配、大消息丢帧）、
#   节点 → launch（参数没透传，用的还是旧默认值）。
# 这些错误在算法测试里一条都暴露不出来，必须有一条真正跑起来的链路。
#
# 用法：
#   ./check_node_output.sh          # 正常跑，日志写进 results/
#   KEEP=1 ./check_node_output.sh   # 保留临时场景目录，便于手工 rviz 复看
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$HERE/../ros2_ws"
RES="$HERE/../results"
BIN="$WS/build/itl_armor/make_armor_targets"
TMP="${TMPDIR:-/tmp}/itl_e2e"
FPS="${FPS:-5.0}"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
mkdir -p "$RES"

# 1280x960x3 的图像一条消息 3.7 MB。不开共享内存时实测「相机端 5.0 fps、订阅端 0.2 fps」，
# 数据在传输层就丢了 —— 这不是算法问题，但会让端到端测试看起来像算法挂了。
export FASTRTPS_DEFAULT_PROFILES_FILE="$WS/install/itl_camera/share/itl_camera/config/fastdds_shm.xml"

if [ ! -x "$BIN" ]; then
  echo "找不到 $BIN，先在 ros2_ws 下 colcon build" >&2
  exit 1
fi

# 每个目录只放**一张**图：回放是按文件名排序循环的，一张图意味着抓到的消息是确定的，
# 断言才能固定下来（「这一条消息对应哪张图」不能靠运气）。
# 注意必须显式给 --dist 和 --yaw：合成器的默认 --dist 是 `1,1.5,2,3,4,5,6`，
# 一次会生成 7 张图 —— 那样目录里就有 7 张，断言虽然还能过，但过的是「碰巧抓到的那张」。
prepare() {   # $1=目录 $2=光照预设 $3=型号 $4=颜色
  rm -rf "$1" && mkdir -p "$1"
  "$BIN" --scene "$1" --light "$2" --size "$3" --color "$4" \
    --dist "${DIST:-3}" --yaw 0 > /dev/null 2>&1
  local n
  n=$(ls "$1"/*.png 2>/dev/null | wc -l)
  if [ "$n" != "1" ]; then
    echo "  [FAIL] 期望目录里恰好 1 张图，实际 $n 张（$1）" >&2
    return 1
  fi
}

# 停 launch 必须「有界」：ros2 launch 收到一个 SIGINT 后不一定会立刻退
# （它要逐个让子节点优雅退出），而 `wait` 会一直等下去。
# 实测过一次：脚本卡在 wait 上三分钟，看起来像「测试挂了」而不是「测试失败」——
# 测试脚本自己卡死比测试失败更糟，因为它不会给出任何结论。
# 所以这里 TERM → 轮询 2 s → KILL，绝不用阻塞式 wait。
stop_launch() {
  [ -z "${LAUNCH_PID:-}" ] && return 0
  kill -TERM "$LAUNCH_PID" 2>/dev/null
  local i
  for i in $(seq 1 20); do
    kill -0 "$LAUNCH_PID" 2>/dev/null || break
    sleep 0.1
  done
  kill -KILL "$LAUNCH_PID" 2>/dev/null
  LAUNCH_PID=""
}

cleanup() {
  stop_launch
  pkill -f armor_detector_node 2>/dev/null
  pkill -f itl_camera/camera_node 2>/dev/null
  [ "${KEEP:-0}" = "1" ] || rm -rf "$TMP"
}
trap cleanup EXIT

# $1=颜色 $2=光照 $3=型号 $4=输出 yaml
run_case() {
  local color="$1" light="$2" size="$3" out="$4"
  local dir="$TMP/${color}_${size}"
  prepare "$dir" "$light" "$size" "$color"

  echo "---- $color / $size / 光照 $light ----"
  ros2 launch itl_armor armor.launch.py source:=mock replay_dir:="$dir" \
    fps:="$FPS" enemy_color:="$color" > "$out.log" 2>&1 &
  LAUNCH_PID=$!
  sleep 4            # 等两个节点起来、话题建立

  # --once 抓一条就退出。用 timeout 兜住「一条都没收到」的情况，
  # 否则脚本会挂在这里，看起来像卡死而不是失败。
  timeout 15 ros2 topic echo /itl/armor/observations --once > "$out" 2>&1 || true
  stop_launch

  if ! grep -q "armors:" "$out"; then
    echo "  [FAIL] 没抓到 /itl/armor/observations 消息"
    echo "        节点日志见 $out.log"
    return 1
  fi
  # 节点自己的统计行也一起留下：它能证明消息是「持续」在发，而不是只有第一条
  grep -E "已处理" "$out.log" | tail -2
  python3 "$HERE/check_output_contract.py" "$out" --color "$color" --size "$size"
}

rc=0
run_case red normal small "$RES/07_node_red_small.yaml" || rc=1
run_case blue dark large "$RES/07_node_blue_large.yaml" || rc=1

echo
if [ "$rc" -eq 0 ]; then
  echo "端到端验证通过：节点确实发布了带四角点/颜色/置信度的观测消息"
else
  echo "端到端验证失败，见上面的 [FAIL] 行"
fi
exit "$rc"
