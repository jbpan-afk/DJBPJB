#!/usr/bin/env bash
# 一条命令重跑本作业的全部证据（讲义 7.2.2 / 7.2.3 / 7.2.4）。
#
# 为什么要有这个脚本：
# 讲义要求「离线程序与 ROS 节点共用同一份库和同一套参数，结果必须能复现」。
# 复现的前提是「证据能从零重算」，而不是把上一次跑出来的图片和日志当成品贴进作业。
# 评审（或者三天后的我自己）删掉 results/ 之后跑这一条命令，应该得到同样的表。
#
# 用法：
#   tools/run_evidence.sh            # 全部重跑
#   tools/run_evidence.sh --keep     # 保留旧证据（不删 results/）
#
# 前置：本机 ROS 2 Humble 可用（脚本会自己 source），且已 colcon build 过。
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

OFFLINE="$ROOT/ros2_ws/install/itl_armor/lib/itl_armor/armor_offline"
PARAMS="$ROOT/ros2_ws/src/itl_armor/config/armor.yaml"
IMAGE="$ROOT/data/offline_01.png"
PY=/usr/bin/python3         # 带 numpy / Pillow / scipy 的那个；PATH 上的 python3 是 3.13，没有

if [ ! -x "$OFFLINE" ]; then
  echo "找不到 $OFFLINE"
  echo "先编译：cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3"
  exit 2
fi
if [ ! -f "$IMAGE" ]; then
  echo "找不到离线原图 $IMAGE"
  exit 2
fi

if [ "${1:-}" != "--keep" ]; then
  echo "== 清空 results/（加 --keep 可保留）"
  rm -rf "$ROOT/results"
fi
mkdir -p "$ROOT/results"

echo
echo "== 0. 编码与构建信息（性能数字必须和构型绑在一起说）"
{
  echo "生成时间：$(date -Iseconds)"
  echo "内核：$(uname -srm)"
  echo "编译器：$(c++ --version | head -1)"
  echo "OpenCV：$(pkg-config --modversion opencv4 2>/dev/null || echo '未知')"
  echo "构建类型：Release（CMakeLists.txt 里强制，见文件内注释）"
  echo "参数文件：ros2_ws/src/itl_armor/config/armor.yaml"
} | tee "$ROOT/results/00_env.txt"

echo
echo "== 1. 离线检测（标注图 + JSON + 中间图）"
"$OFFLINE" "$IMAGE" \
  --params "$PARAMS" \
  --out /tmp/ev_out \
  --json "$ROOT/results/offline_01.json" \
  --stages --debug \
  2>&1 | tee "$ROOT/results/01_offline.log"

# 标注图与中间图搬到 results/ 下（/tmp 会被清掉，证据必须在仓库里）
mkdir -p "$ROOT/results/debug"
cp -f /tmp/ev_out/offline_01_annotated.png "$ROOT/results/offline_01_annotated.png" 2>/dev/null
# 中间图（亮度特征 / 二值掩膜 / 灯条图）与数字切图都进 debug/，只作排错用
cp -f /tmp/ev_out/offline_01_feature.png /tmp/ev_out/offline_01_binary.png \
      /tmp/ev_out/offline_01_bars.png "$ROOT/results/debug/" 2>/dev/null
cp -f /tmp/ev_out/offline_01_number_*.png "$ROOT/results/debug/" 2>/dev/null
ls -1 /tmp/ev_out > "$ROOT/results/01_offline_files.txt"

echo
echo "== 1.5 复现性自检（同一张图跑两遍；再把同一张图放进目录里连跑两次）"
{
  echo "# 复现性自检"
  echo
  echo "## 1) 两次独立进程、同一张图、同一份参数：检测结果应完全相同"
  echo "（比的是「阈值 / 逐级计数 / 每块板的颜色、尺寸、四角点」，**不比 detect_ms** ——"
  echo " 耗时本来就每次不同，把它算进「复现性」只会让这个自检永远报红。）"
  "$OFFLINE" "$IMAGE" --params "$PARAMS" --out /tmp/rp1 --json /tmp/rp1.json > /dev/null 2>&1
  "$OFFLINE" "$IMAGE" --params "$PARAMS" --out /tmp/rp2 --json /tmp/rp2.json > /dev/null 2>&1
  "$PY" - <<'EOF'
import json
def sig(path):
    fr = json.load(open(path))[0]
    return {
        "threshold": fr["threshold"], "passes": fr["passes"], "stages": fr["stages"],
        "armors": [(a["color"], a["size"], round(a["confidence"], 9), a["corners"])
                   for a in fr["armors"]],
    }
a, b = sig('/tmp/rp1.json'), sig('/tmp/rp2.json')
print("结果：%s" % ("**完全一致**（阈值/计数/角点逐位相同）" if a == b else "**不一致** —— 有跨进程的不确定因素"))
print("  阈值 %d，档数 %d，灯条 %d，板 %d" % (
    a["threshold"], a["passes"], a["stages"]["bars_union"], len(a["armors"])))
EOF
  echo
  echo "## 2) 一个 Detector 实例连跑两张同样的图（放在目录里，按文件名排序）"
  echo "如果第二帧的结果和第一帧不同，说明库里有跨帧残留状态 —— 那就不是无状态库。"
  mkdir -p /tmp/rp_dir && cp -f "$IMAGE" /tmp/rp_dir/a_same.png && cp -f "$IMAGE" /tmp/rp_dir/b_same.png
  "$OFFLINE" /tmp/rp_dir --params "$PARAMS" --out /tmp/rp3 --json /tmp/rp3.json > /dev/null 2>&1
  "$PY" - <<'EOF'
import json
f = json.load(open('/tmp/rp3.json'))
def key(x):
    return [(a['color'], a['size'], round(a['confidence'], 6), a['corners']) for a in x['armors']]
same = key(f[0]) == key(f[1])
print("帧数：%d；两帧检测结果：%s" % (len(f), "**完全一致**" if same else "**不一致**"))
for i, fr in enumerate(f):
    print("  帧 %d：%d 块  阈值 %d  灯条 %d" % (
        i, len(fr['armors']), fr['threshold'], fr['stages']['bars_union']))
EOF
} | tee "$ROOT/results/00_repro.txt"

echo
echo "== 2. 精度评估（7.2.2：角点顺序与贴合度）"
"$PY" tools/evaluate.py --det "$ROOT/results/offline_01.json" --gt data/gt.json \
  --out "$ROOT/results/T5_metrics.md" | tee "$ROOT/results/02_evaluate.log"

echo
echo "== 3. 特征分布（7.2.4：阈值扫描的依据）"
"$PY" tools/probe_features.py --image "$IMAGE" --gt data/gt.json \
  --out "$ROOT/results/T3_feature_dist.md" > "$ROOT/results/03_probe.log"
echo "已写 results/T3_feature_dist.md"

echo
echo "== 4. 逐级通过表 / 阈值扫描 / 失效枚举（7.2.3、7.2.4）"
"$PY" tools/diagnose.py --offline "$OFFLINE" | tee "$ROOT/results/04_diagnose.log"

echo
echo "== 5. 节点运行契约（6.2 / 6.3：四种状态 + header 透传 + 端到端延迟）"
if [ -f /opt/ros/humble/setup.bash ] && [ -f ros2_ws/install/setup.bash ]; then
  # 子 shell 里 source，避免把 ROS 环境泄漏到本脚本后面可能加的其它步骤
  # set +u 是必须的：ROS 的 setup.bash 里引用了未定义变量（AMENT_TRACE_SETUP_FILES），
  # 而本脚本开头是 `set -u`，直接 source 会报「未绑定的变量」并中断。
  ( set +u; source /opt/ros/humble/setup.bash; source ros2_ws/install/setup.bash; \
    "$PY" tools/node_contract_test.py ) 2>&1 | tee "$ROOT/results/05_node_contract.log" | tail -30
else
  echo "（跳过：没检测到 ros2 环境，先 source /opt/ros/humble/setup.bash）"
fi

echo
echo "== 6. 产物清单"
ls -1 "$ROOT/results" | sed 's/^/   /'
echo
echo "全部证据已生成到 results/"
