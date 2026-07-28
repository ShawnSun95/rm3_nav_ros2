#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros

MAP_FILE="${MAP_FILE:-${WORKSPACE}/maps/map.yaml}"
GLOBALMAP_PCD="${GLOBALMAP_PCD:-${WORKSPACE}/maps/map.pcd}"
NAV_RVIZ="${NAV_RVIZ:-true}"

exec ros2 launch rm3_bringup navigation.launch.py \
  map:="${MAP_FILE}" globalmap_pcd:="${GLOBALMAP_PCD}" rviz:="${NAV_RVIZ}"
