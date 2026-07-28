#!/usr/bin/env bash
# ============================================================================
# ORB-SLAM3 单目-惯性鱼眼 (Mono_Inertial) + rosbag 一键启动
#
# 用法:
#   ./run_mono_inertial.sh                 # 默认 1.0x 回放新 bag
#   ./run_mono_inertial.sh 1.0             # 指定回放倍率
#   BAG_PATH=/path/to/x.bag IMU_TOPIC_BAG=/imu/data ./run_mono_inertial.sh
#
# 注意:
#   1) 当前 bag (cam_odom_scan_2026-08-05-14-49-10.bag, 基准 map 包) 里没有 IMU 话题，
#      直接运行会因收不到 IMU 而无法初始化；需提供带 /imu 数据的 bag，
#      或通过 IMU_TOPIC_BAG 指定实际 IMU 话题。
#   2) IMU 噪声/外参请在 Examples/Monocular-Inertial/cam1_fisheye_imu.yaml
#      中按实际标定结果填写。
#
# 输出: 无 (原版 Mono_Inertial 节点不保存轨迹文件; 是否保存由配置文件 System.SaveTrajectory 决定)
# ============================================================================
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
NODE="Mono_Inertial"
CONFIG="${CONFIG:-$REPO_ROOT/my_cameras/config/fisheye/cam1_fisheye_imu.yaml}"
BAG_PATH="${BAG_PATH:-/home/wsa/slam_ws/data/visual_mapping_datasets/cam_odom_scan_2026-08-05-14-49-10.bag}"
BAG_IMAGE_TOPIC="${BAG_IMAGE_TOPIC:-/camera/cam1/image_raw}"
BAG_IMU_TOPIC="${BAG_IMU_TOPIC:-/imu}"
SLAM_IMAGE_TOPIC="/camera/image_raw"
SLAM_IMU_TOPIC="/imu"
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

# ---------- 检查 bag 是否含 IMU 话题 ----------
if ! rosbag info "$BAG_PATH" 2>/dev/null | grep -qE "[[:space:]]${BAG_IMU_TOPIC}[[:space:]]"; then
  echo "[!] 警告: bag 中未找到 IMU 话题 '$BAG_IMU_TOPIC'。" >&2
  echo "    单目-惯性模式收不到 IMU 将无法初始化，请改用含 IMU 的 bag" >&2
  echo "    或设置 IMU_TOPIC_BAG=<实际话题> 后重新运行。" >&2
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
echo "    话题: $BAG_IMAGE_TOPIC -> $SLAM_IMAGE_TOPIC"
echo "         $BAG_IMU_TOPIC -> $SLAM_IMU_TOPIC (rate=${RATE})"
rosbag play --rate "$RATE" "$BAG_PATH" \
  "$BAG_IMAGE_TOPIC:=$SLAM_IMAGE_TOPIC" \
  "$BAG_IMU_TOPIC:=$SLAM_IMU_TOPIC" &
BAG_PID=$!

set +e
wait "$BAG_PID"
BAG_STATUS=$?
set -e
echo "[*] bag 回放结束(exit=$BAG_STATUS)。"
echo "    SLAM 保持运行，Pangolin 地图窗口与当前帧图像窗口保持打开。"
echo "    请查看地图；确认后按 Ctrl+C 结束 (原版 Mono_Inertial 不保存轨迹文件)。"
set +e
wait "$SLAM_PID"
SLAM_STATUS=$?
set -e
echo "[*] SLAM 已退出(exit=$SLAM_STATUS)"

[ "$ROSCORE_STARTED" -eq 1 ] && kill "$ROSCORE_PID" 2>/dev/null || true

echo "[*] 完成。注意: 原版 Mono_Inertial 节点不保存轨迹文件。"
