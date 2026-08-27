#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros

use_patchwork=false
case "${1:-}" in
  "")
    ;;
  --patchwork)
    use_patchwork=true
    ;;
  -h|--help)
    echo "用法：$0 [--patchwork]"
    exit 0
    ;;
  *)
    echo "未知参数：$1" >&2
    echo "用法：$0 [--patchwork]" >&2
    exit 2
    ;;
esac

PATCHWORK_SHARE="$(ros2 pkg prefix --share patchworkpp)"
FAST_LIO_PARAMS="${FAST_LIO_PARAMS:-${PATCHWORK_SHARE}/config/fast_lio_rm3.yaml}"
PATCHWORKPP_PARAMS="${PATCHWORKPP_PARAMS:-${PATCHWORK_SHARE}/config/patchworkpp_rm3.yaml}"
SLAM_RVIZ="${SLAM_RVIZ:-true}"
SLAM_USE_SIM_TIME="${SLAM_USE_SIM_TIME:-false}"
MAPS_DIR="${MAPS_DIR:-${WORKSPACE}/maps}"
MAP_NAME="${MAP_NAME:-map.pcd}"
MAP_PATH="${MAP_PATH:-${MAPS_DIR}/${MAP_NAME}}"
NONGROUND_MAP_NAME="${NONGROUND_MAP_NAME:-${MAP_NAME%.pcd}_nonground.pcd}"
NONGROUND_MAP_PATH="${NONGROUND_MAP_PATH:-${MAPS_DIR}/${NONGROUND_MAP_NAME}}"
AUTO_SAVE_INTERVAL="${AUTO_SAVE_INTERVAL:-60}"
mkdir -p "${MAPS_DIR}"

launch_pid=""
autosave_pid=""
cleaned_up=false

call_save_service() {
  local service_name="$1"
  local label="$2"
  local path="$3"
  if ros2 service type "${service_name}" >/dev/null 2>&1; then
    echo "正在保存${label}：${path}"
    timeout 30 ros2 service call "${service_name}" std_srvs/srv/Trigger '{}' || true
  fi
}

save_maps() {
  call_save_service /map_save "完整 PCD" "${MAP_PATH}"
  if [[ "${use_patchwork}" == true ]]; then
    call_save_service /nonground_map_save "非地面 PCD" "${NONGROUND_MAP_PATH}"
  fi
}

cleanup() {
  if [[ "${cleaned_up}" == true ]]; then
    return
  fi
  cleaned_up=true
  [[ -n "${autosave_pid}" ]] && kill "${autosave_pid}" 2>/dev/null || true
  save_maps
  if [[ -n "${launch_pid}" ]]; then
    kill -INT -- "-${launch_pid}" 2>/dev/null ||
      kill -INT "${launch_pid}" 2>/dev/null || true
    wait "${launch_pid}" 2>/dev/null || true
  fi
  echo "完整 PCD：${MAP_PATH}"
  if [[ "${use_patchwork}" == true ]]; then
    echo "非地面 PCD：${NONGROUND_MAP_PATH}"
  fi
}
trap cleanup INT TERM EXIT

if [[ "${use_patchwork}" == true ]]; then
  echo "建图模式：FAST-LIO + Patchwork++"
  echo "非地面 PCD：${NONGROUND_MAP_PATH}"
else
  echo "建图模式：FAST-LIO"
fi
echo "完整 PCD：${MAP_PATH}"

setsid ros2 launch patchworkpp rm3_mapping.launch.py \
  use_sim_time:="${SLAM_USE_SIM_TIME}" \
  use_patchwork:="${use_patchwork}" \
  rviz:="${SLAM_RVIZ}" \
  fast_lio_params:="${FAST_LIO_PARAMS}" \
  patchworkpp_params:="${PATCHWORKPP_PARAMS}" \
  map_file_path:="${MAP_PATH}" \
  nonground_map_file_path:="${NONGROUND_MAP_PATH}" &
launch_pid=$!

(
  while kill -0 "${launch_pid}" 2>/dev/null; do
    sleep "${AUTO_SAVE_INTERVAL}"
    kill -0 "${launch_pid}" 2>/dev/null || break
    save_maps
  done
) &
autosave_pid=$!

wait "${launch_pid}" || true
