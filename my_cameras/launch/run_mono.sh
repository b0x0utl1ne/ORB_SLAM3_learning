#!/usr/bin/env bash
# ============================================================================
# ORB-SLAM3 单目鱼眼 (Mono) + rosbag 一键启动
#
# 用法:
#   ./run_mono.sh                 # 默认 1.0x 回放新 bag
#   ./run_mono.sh 1.0             # 指定回放倍率(更快但可能丢帧)
#   BAG_PATH=/path/to/x.bag ./run_mono.sh
#   BAG_IMAGE_TOPIC=/camera/cam1/image_raw ./run_mono.sh   # 换 bag 时改话题

#
# 结束条件: bag 回放完成后 SLAM 保持运行(地图/图像窗口不关闭)，
#          按 Ctrl+C 结束；是否保存轨迹/位姿由配置文件 System.SaveTrajectory 决定。
# 输出: 仓库根目录 KeyFrameTrajectory.txt (System.SaveTrajectory=1 时)
# ============================================================================
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
NODE="Mono"
CONFIG="${CONFIG:-$REPO_ROOT/my_cameras/config/fisheye/cam1_fisheye.yaml}"
BAG_PATH="${BAG_PATH:-/home/wsa/slam_ws/data/visual_mapping_datasets/cam_odom_scan_2026-08-05-14-49-10.bag}"
BAG_IMAGE_TOPIC="${BAG_IMAGE_TOPIC:-/camera/cam1/image_raw}"
SLAM_IMAGE_TOPIC="/camera/image_raw"
RATE="${RATE:-1.0}"
[ $# -ge 1 ] && RATE="$1"

set +u  # devel setup.bash 内部会引用 CATKIN_SHELL，set -u 下需临时关闭
source "$REPO_ROOT/Examples_old/ROS/devel/setup.bash"
set -u


# ---------- 前置检查 ----------
for f in "$BAG_PATH" "$CONFIG" "$REPO_ROOT/Vocabulary/ORBvoc.txt"; do
  [ -f "$f" ] || { echo "[错误] 文件不存在: $f" >&2; exit 1; }
done
command -v rosrun >/dev/null 2>&1 || { echo "[错误] 未找到 rosrun，请在容器内执行" >&2; exit 1; }
if [ -z "${DISPLAY:-}" ]; then
  echo "[警告] 未检测到 DISPLAY，Pangolin Viewer 可能无法启动(需在带图形界面的终端运行)" >&2
fi

# ---------- 启动 roscore(如未运行) ----------
ROSCORE_STARTED=0
if ! rostopic list >/dev/null 2>&1; then
  echo "[*] 启动 roscore ..."
  roscore >/dev/null 2>&1 &
  ROSCORE_PID=$!
  ROSCORE_STARTED=1
  for _ in $(seq 1 30); do
    rostopic list >/dev/null 2>&1 && break
    sleep 1
  done
  rostopic list >/dev/null 2>&1 || { echo "[错误] roscore 启动失败" >&2; exit 1; }
fi

# ---------- 启动 SLAM 节点 ----------
echo "[*] 启动 ORB-SLAM3 $NODE"
echo "    配置文件: $CONFIG"
cd "$REPO_ROOT"
rosrun ORB_SLAM3 "$NODE" "$REPO_ROOT/Vocabulary/ORBvoc.txt" "$CONFIG" &
SLAM_PID=$!

cleanup() {
  kill -INT "${BAG_PID:-}" 2>/dev/null || true
  kill -INT "$SLAM_PID" 2>/dev/null || true
  wait "${BAG_PID:-}" 2>/dev/null || true
  wait "$SLAM_PID" 2>/dev/null || true
  [ "$ROSCORE_STARTED" -eq 1 ] && kill "$ROSCORE_PID" 2>/dev/null || true
  exit 0
}
trap cleanup INT TERM

# ---------- 等待 SLAM 订阅图像话题 ----------
echo "[*] 等待 $NODE 订阅 $SLAM_IMAGE_TOPIC ..."
READY=0
for _ in $(seq 1 90); do
  if rostopic info "$SLAM_IMAGE_TOPIC" 2>/dev/null | grep -q "\* /$NODE "; then
    READY=1
    break
  fi
  if ! kill -0 "$SLAM_PID" 2>/dev/null; then
    echo "[错误] $NODE 进程已退出" >&2
    wait "$SLAM_PID" 2>/dev/null || true
    exit 1
  fi
  sleep 1
done
if [ "$READY" -ne 1 ]; then
  echo "[错误] 等待 $NODE 订阅超时(90s)，请检查控制台输出" >&2
  kill -INT "$SLAM_PID" 2>/dev/null || true
  wait "$SLAM_PID" 2>/dev/null || true
  exit 1
fi
sleep 2

# ---------- 回放 rosbag ----------
echo "[*] 回放: $BAG_PATH"
echo "    话题: $BAG_IMAGE_TOPIC -> $SLAM_IMAGE_TOPIC (rate=${RATE})"
rosbag play --rate "$RATE" "$BAG_PATH" "$BAG_IMAGE_TOPIC:=$SLAM_IMAGE_TOPIC" &
BAG_PID=$!

set +e
wait "$BAG_PID"
BAG_STATUS=$?
set -e
echo "[*] bag 回放结束(exit=$BAG_STATUS)。"
echo "    SLAM 保持运行，Pangolin 地图窗口与当前帧图像窗口保持打开。"
echo "    请查看地图；确认后按 Ctrl+C 结束 (是否保存轨迹/位姿由配置文件 System.SaveTrajectory 决定)。"
set +e
wait "$SLAM_PID"
SLAM_STATUS=$?
set -e
echo "[*] SLAM 已退出(exit=$SLAM_STATUS)"

[ "$ROSCORE_STARTED" -eq 1 ] && kill "$ROSCORE_PID" 2>/dev/null || true

echo "[*] 完成。轨迹/位姿是否保存由配置文件 System.SaveTrajectory 决定 (1=保存到 $REPO_ROOT, 0=不保存)。"
