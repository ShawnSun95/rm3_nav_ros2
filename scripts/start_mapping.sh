#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

use_patchwork=false
case "${1:-}" in
  "")
    ;;
  --patchwork)
    use_patchwork=true
    ;;
  -h|--help)
    echo "用法：$0 [--patchwork]"
    echo "  无参数       仅运行 FAST-LIO"
    echo "  --patchwork  运行 FAST-LIO + Patchwork++ 并生成非地面地图"
    exit 0
    ;;
  *)
    echo "未知参数：$1" >&2
    echo "用法：$0 [--patchwork]" >&2
    exit 2
    ;;
esac

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "未找到 gnome-terminal，请先安装：sudo apt install gnome-terminal" >&2
  exit 1
fi

slam_command="'${SCRIPT_DIR}/start_slam.sh'"
if [[ "${use_patchwork}" == true ]]; then
  slam_command+=" --patchwork"
  echo "启动建图：激光雷达、ByNav/IMU、FAST-LIO + Patchwork++"
else
  echo "启动建图：激光雷达、ByNav/IMU、FAST-LIO"
fi

gnome-terminal --tab --title="RM3 LiDAR" -- bash -lc "'${SCRIPT_DIR}/start_lidar.sh'; exec bash" &
sleep 3
gnome-terminal --tab --title="RM3 ByNav" -- bash -lc "'${SCRIPT_DIR}/start_bynav.sh'; exec bash" &
sleep 3
gnome-terminal --tab --title="RM3 SLAM" -- bash -lc "${slam_command}; exec bash" &

echo "建图节点已分标签页启动。完成后在 SLAM 标签页按 Ctrl+C 保存并停止。"
