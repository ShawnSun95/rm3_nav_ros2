#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "未找到 gnome-terminal，请先安装：sudo apt install gnome-terminal" >&2
  exit 1
fi

echo "启动导航：底盘、激光雷达、ByNav/IMU、定位与 Nav2"

gnome-terminal --tab --title="RM3 Base" -- bash -lc "'${SCRIPT_DIR}/start_base.sh'; exec bash" &
sleep 2
gnome-terminal --tab --title="RM3 LiDAR" -- bash -lc "'${SCRIPT_DIR}/start_lidar.sh'; exec bash" &
sleep 3
gnome-terminal --tab --title="RM3 ByNav" -- bash -lc "'${SCRIPT_DIR}/start_bynav.sh'; exec bash" &
sleep 3
gnome-terminal --tab --title="RM3 Navigation" -- bash -lc "'${SCRIPT_DIR}/start_nav.sh'; exec bash" &

echo "导航节点已分标签页启动。"

