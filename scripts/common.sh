#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

setup_ros() {
  local restore_nounset=false
  if [[ $- == *u* ]]; then
    restore_nounset=true
    set +u
  fi

  if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
  elif [[ -f /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
  else
    echo "未找到 ROS 2 环境，请检查 /opt/ros。" >&2
    return 1
  fi

  if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
    echo "未找到 ${WORKSPACE}/install/setup.bash，请先执行 colcon build。" >&2
    return 1
  fi
  source "${WORKSPACE}/install/setup.bash"

  if [[ "${restore_nounset}" == true ]]; then
    set -u
  fi
}
