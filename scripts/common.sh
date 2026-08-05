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

setup_serial_low_latency() {
  local port="$1"
  local enabled="${2:-true}"

  if [[ "${enabled}" != "true" && "${enabled}" != "1" && "${enabled}" != "yes" ]]; then
    return 0
  fi

  if [[ ! -e "${port}" ]]; then
    echo "警告：串口 ${port} 不存在，跳过 low_latency 设置。" >&2
    return 0
  fi

  if ! command -v setserial >/dev/null 2>&1; then
    echo "警告：未找到 setserial，无法设置 ${port} low_latency。可安装：sudo apt install setserial" >&2
    return 0
  fi

  if setserial -a "${port}" 2>/dev/null | grep -q 'low_latency'; then
    echo "${port} 已启用 low_latency。"
    return 0
  fi

  echo "设置 ${port} low_latency，降低 USB 串口 IMU 批量延迟..."
  if [[ "${EUID}" -eq 0 ]]; then
    setserial "${port}" low_latency
  else
    sudo setserial "${port}" low_latency
  fi
}
