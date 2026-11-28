#!/usr/bin/env bash
# ============================================================================
# 迈德威视 MVSDK (linuxSDK_V2.1.0.49) 一键安装脚本
#
# 用法：
#   sudo ./install_mvsdk.sh                       # 用同目录下解压好的 SDK
#   sudo ./install_mvsdk.sh /path/to/linuxSDK     # 指定 SDK 解压目录
#   sudo ./install_mvsdk.sh linuxSDK_V2.1.0.49.tar.gz   # 直接给压缩包
#
# 安装位置（与 itl_camera 的 CMakeLists 探测路径一致）：
#   头文件 -> /usr/local/include/{CameraApi,CameraDefine,CameraStatus}.h
#   库     -> /usr/local/lib/libMVSDK.so   (x86_64)
#   udev   -> /etc/udev/rules.d/99-mindvision.rules
#
# 为什么不用官方 install.sh：
#   1) 它把库塞进 /lib（= /usr/lib），和包管理器抢地盘；
#   2) 它自带的 88-mvusb.rules 末尾是坏的（"..., A\"" / "R\"" 截断），
#      udev 解析会报 invalid rule；
#   3) 它的 99-mvusb.rules 写 GROUP="mvusb_dev"，这个组系统里根本不存在，
#      规则加载时报错，权限也不生效。
#   本脚本用一条干净的规则替代上面两个。
# ============================================================================
set -euo pipefail

SRC="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/linuxSDK_V2.1.0.49}"
PREFIX="${PREFIX:-/usr/local}"

die() { echo "错误：$*" >&2; exit 1; }

[ "$(id -u)" -eq 0 ] || die "需要 root 权限，请用 sudo 运行"

# --- 1. 拿到解压后的 SDK 目录 ----------------------------------------------
if [ -f "$SRC" ]; then
  case "$SRC" in
    *.tar.gz|*.tgz)
      echo "[1/5] 解压 $SRC"
      WORK=$(mktemp -d)
      tar -xzmf "$SRC" -C "$WORK"
      # 压缩包内是扁平结构（install.sh/include/lib 直接在根）
      SRC="$WORK"
      ;;
    *) die "不认识的压缩格式：$SRC（只支持 .tar.gz）" ;;
  esac
fi
[ -f "$SRC/include/CameraApi.h" ] || die "$SRC 下找不到 include/CameraApi.h，请确认路径"

# --- 2. 选对应架构的库 ------------------------------------------------------
ARCH=$(uname -m)
case "$ARCH" in
  x86_64)         LIBDIR=x64 ;;
  aarch64|arm64)  LIBDIR=arm64 ;;
  i?86)           LIBDIR=x86 ;;
  armv7l|armv6l)  LIBDIR=arm ;;
  *) die "未支持的架构：$ARCH" ;;
esac
[ -f "$SRC/lib/$LIBDIR/libMVSDK.so" ] || die "缺少 lib/$LIBDIR/libMVSDK.so"

# --- 3. 拷头文件和库 --------------------------------------------------------
echo "[2/5] 安装头文件到 $PREFIX/include"
install -d "$PREFIX/include"
install -m 644 "$SRC"/include/CameraApi.h \
               "$SRC"/include/CameraDefine.h \
               "$SRC"/include/CameraStatus.h "$PREFIX/include/"

echo "[3/5] 安装库到 $PREFIX/lib（架构 $ARCH → lib/$LIBDIR）"
install -d "$PREFIX/lib"
install -m 755 "$SRC/lib/$LIBDIR/libMVSDK.so" "$PREFIX/lib/libMVSDK.so"

# --- 4. udev 规则（替代原厂那两个有问题的文件） -----------------------------
echo "[4/5] 写入 udev 规则"
cat > /etc/udev/rules.d/99-mindvision.rules <<'EOF'
# MindVision 工业相机：普通用户免 sudo 访问 USB 设备
# f622 = 迈德威视 USB3 相机（如 SUA133GC），080b = 部分早期型号
SUBSYSTEM=="usb", ATTRS{idVendor}=="f622", MODE="0666"
SUBSYSTEM=="usb", ATTRS{idVendor}=="080b", MODE="0666"
EOF
chmod 644 /etc/udev/rules.d/99-mindvision.rules
# 顺手把原厂那两条坏规则挪走（如果你之前跑过官方 install.sh）—— 只改名，不删除
for f in /etc/udev/rules.d/88-mvusb.rules /etc/udev/rules.d/99-mvusb.rules; do
  [ -f "$f" ] && mv -f "$f" "$f.bak" && echo "  已停用原厂规则：$f → $f.bak"
done

# --- 5. 刷新缓存 ------------------------------------------------------------
echo "[5/5] 刷新 ld 缓存与 udev"
if [ -d /etc/ld.so.conf.d ]; then
  echo "$PREFIX/lib" > /etc/ld.so.conf.d/mindvision.conf
fi
ldconfig
udevadm control --reload-rules
udevadm trigger --subsystem-match=usb || true

# --- 验证 -------------------------------------------------------------------
echo
echo "===== 验证 ====="
ls -l "$PREFIX/include/CameraApi.h" "$PREFIX/lib/libMVSDK.so"
if ldconfig -p | grep -q libMVSDK; then
  echo "✓ ldconfig 已收录 libMVSDK"
else
  echo "✗ ldconfig 没收录 libMVSDK，检查 /etc/ld.so.conf.d/mindvision.conf"
fi
echo
echo "下一步（拔插一次相机，然后在你自己的终端里）："
echo "  source /opt/ros/humble/setup.bash"
echo "  cd ~/WorkBuddy/RM/lecture03_homework/ros2_ws"
echo "  colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3"
echo "  grep 'itl_camera:' log/latest_build/itl_camera/stdout_stderr.log"
echo "  期望看到：-- itl_camera: 找到迈德威视 MVSDK：/usr/local/lib/libMVSDK.so"
