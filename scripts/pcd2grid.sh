#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros

PCD_FILE="${PCD_FILE:-${WORKSPACE}/maps/map.pcd}"
MAP_OUTPUT="${MAP_OUTPUT:-${WORKSPACE}/maps/map}"

if [[ ! -s "${PCD_FILE}" ]]; then
  echo "PCD 文件不存在或为空：${PCD_FILE}" >&2
  echo "请先完成建图并确认 ${WORKSPACE}/maps/map.pcd 已保存。" >&2
  exit 1
fi

echo "输入 PCD：${PCD_FILE}"
echo "输出地图：${MAP_OUTPUT}.pgm 和 ${MAP_OUTPUT}.yaml"
exec ros2 launch pcd2grid pcd2grid.launch.py \
  pcd_file:="${PCD_FILE}" map_output:="${MAP_OUTPUT}"
