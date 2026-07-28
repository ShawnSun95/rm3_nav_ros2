#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros

SLAM_CONFIG_PATH="${SLAM_CONFIG_PATH:-${WORKSPACE}/src/navigation/rm3_bringup/config}"
SLAM_CONFIG="${SLAM_CONFIG:-fast_lio.yaml}"
SLAM_RVIZ="${SLAM_RVIZ:-true}"
MAPS_DIR="${MAPS_DIR:-${WORKSPACE}/maps}"
MAP_NAME="${MAP_NAME:-map.pcd}"
MAP_PATH="${MAP_PATH:-${MAPS_DIR}/${MAP_NAME}}"
AUTO_SAVE_INTERVAL="${AUTO_SAVE_INTERVAL:-60}"
mkdir -p "${MAPS_DIR}"

launch_pid=""
autosave_pid=""
cleaned_up=false

save_map() {
  if ros2 service type /map_save >/dev/null 2>&1; then
    echo "正在保存 PCD：${MAP_PATH}"
    timeout 30 ros2 service call /map_save std_srvs/srv/Trigger '{}' || true
  fi
}

cleanup() {
  if [[ "${cleaned_up}" == true ]]; then
    return
  fi
  cleaned_up=true
  [[ -n "${autosave_pid}" ]] && kill "${autosave_pid}" 2>/dev/null || true
  save_map
  if [[ -n "${launch_pid}" ]]; then
    kill -INT -- "-${launch_pid}" 2>/dev/null || kill -INT "${launch_pid}" 2>/dev/null || true
    wait "${launch_pid}" 2>/dev/null || true
  fi
  echo "PCD 保存位置：${MAP_PATH}"
}
trap cleanup INT TERM EXIT

echo "本次建图将自动保存到：${MAP_PATH}"
setsid ros2 launch fast_lio mapping.launch.py \
  config_path:="${SLAM_CONFIG_PATH}" config_file:="${SLAM_CONFIG}" \
  rviz:="${SLAM_RVIZ}" map_file_path:="${MAP_PATH}" &
launch_pid=$!

(
  while kill -0 "${launch_pid}" 2>/dev/null; do
    sleep "${AUTO_SAVE_INTERVAL}"
    kill -0 "${launch_pid}" 2>/dev/null || break
    save_map
  done
) &
autosave_pid=$!

wait "${launch_pid}" || true
