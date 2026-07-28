#!/usr/bin/env bash
# ============================================================================
# ORB-SLAM3 USB 相机 (usb_camera) 一键启动
#
# 用法:
#   ./run_usb_camera.sh
#   CONFIG=/path/to/other.yaml ./run_usb_camera.sh
#
# 前置条件:
#   - usb_camera 客户端已运行，虚拟摄像头设备存在 (默认尝试 /dev/video4，失败后 /dev/video1)
#   - 相机标定参数见 my_cameras/config/usb/usb_camera.yaml (当前为近似值)
#
# 结束条件: 关闭 Pangolin Viewer 窗口后自动保存轨迹并退出
# 输出: 仓库根目录 CameraTrajectory.txt / KeyFrameTrajectory.txt
# ============================================================================
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BIN="$REPO_ROOT/my_cameras/bin/mono_usb_camera"
CONFIG="${CONFIG:-$REPO_ROOT/my_cameras/config/usb/usb_camera.yaml}"
VOCAB="$REPO_ROOT/Vocabulary/ORBvoc.txt"

for f in "$BIN" "$CONFIG" "$VOCAB"; do
  [ -f "$f" ] || { echo "[错误] 文件不存在: $f" >&2; exit 1; }
done
if [ -z "${DISPLAY:-}" ]; then
  echo "[警告] 未检测到 DISPLAY，Viewer 可能无法启动(需在带图形界面的终端运行)" >&2
fi

cd "$REPO_ROOT"
echo "[*] 启动 mono_usb_camera (USB 相机)"
echo "    配置: $CONFIG"
exec "$BIN" "$VOCAB" "$CONFIG"
