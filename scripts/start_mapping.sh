#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "未找到 gnome-terminal，请先安装：sudo apt install gnome-terminal" >&2
  exit 1
fi

echo "启动建图：激光雷达、ByNav/IMU、FAST-LIO"

gnome-terminal --tab --title="RM3 LiDAR" -- bash -lc "'${SCRIPT_DIR}/start_lidar.sh'; exec bash" &
sleep 3
gnome-terminal --tab --title="RM3 ByNav" -- bash -lc "'${SCRIPT_DIR}/start_bynav.sh'; exec bash" &
sleep 3
gnome-terminal --tab --title="RM3 SLAM" -- bash -lc "'${SCRIPT_DIR}/start_slam.sh'; exec bash" &

echo "建图节点已分标签页启动。完成后在各标签页按 Ctrl+C 停止。"

