#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros

PCD_FILE="${PCD_FILE:-${WORKSPACE}/maps/map.pcd}"
MAP_OUTPUT="${MAP_OUTPUT:-${WORKSPACE}/maps/map}"
REMOVE_GROUND="${REMOVE_GROUND:-true}"
GROUND_GRID_RESOLUTION="${GROUND_GRID_RESOLUTION:-0.4}"
GROUND_HEIGHT_THRESHOLD="${GROUND_HEIGHT_THRESHOLD:-0.25}"
GROUND_HEIGHT_QUANTILE="${GROUND_HEIGHT_QUANTILE:-0.2}"
GROUND_NEIGHBOR_RADIUS="${GROUND_NEIGHBOR_RADIUS:-1}"
GROUND_MIN_POINTS_PER_CELL="${GROUND_MIN_POINTS_PER_CELL:-3}"
POINTCLOUD_MIN_Z="${POINTCLOUD_MIN_Z:--100.0}"
POINTCLOUD_MAX_Z="${POINTCLOUD_MAX_Z:-100.0}"
OCCUPANCY_GROUND_RELATIVE="${OCCUPANCY_GROUND_RELATIVE:-true}"
OCCUPANCY_MIN_Z="${OCCUPANCY_MIN_Z:-0.2}"
OCCUPANCY_MAX_Z="${OCCUPANCY_MAX_Z:-1.8}"
MAP_RESOLUTION="${MAP_RESOLUTION:-0.10}"

if [[ ! -s "${PCD_FILE}" ]]; then
  echo "PCD 文件不存在或为空：${PCD_FILE}" >&2
  echo "请先完成建图并确认 ${WORKSPACE}/maps/map.pcd 已保存。" >&2
  exit 1
fi

echo "输入 PCD：${PCD_FILE}"
echo "输出地图：${MAP_OUTPUT}.pgm 和 ${MAP_OUTPUT}.yaml"
echo "自动地面过滤：${REMOVE_GROUND}，网格 ${GROUND_GRID_RESOLUTION}m，阈值 ${GROUND_HEIGHT_THRESHOLD}m"
exec ros2 launch pcd2grid pcd2grid.launch.py \
  pcd_file:="${PCD_FILE}" \
  map_output:="${MAP_OUTPUT}" \
  remove_ground:="${REMOVE_GROUND}" \
  ground_grid_resolution:="${GROUND_GRID_RESOLUTION}" \
  ground_height_threshold:="${GROUND_HEIGHT_THRESHOLD}" \
  ground_height_quantile:="${GROUND_HEIGHT_QUANTILE}" \
  ground_neighbor_radius:="${GROUND_NEIGHBOR_RADIUS}" \
  ground_min_points_per_cell:="${GROUND_MIN_POINTS_PER_CELL}" \
  pointcloud_min_z:="${POINTCLOUD_MIN_Z}" \
  pointcloud_max_z:="${POINTCLOUD_MAX_Z}" \
  ground_relative:="${OCCUPANCY_GROUND_RELATIVE}" \
  occupancy_min_z:="${OCCUPANCY_MIN_Z}" \
  occupancy_max_z:="${OCCUPANCY_MAX_Z}" \
  resolution:="${MAP_RESOLUTION}"
