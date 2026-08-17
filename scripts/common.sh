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

# Configure USB-serial low-latency mode via sysfs latency_timer.
# When enabled, sets the timer to 1 ms (minimum) to reduce receive
# latency; when disabled, restores the default 16 ms.
setup_serial_low_latency() {
  local port="${1:?usage: setup_serial_low_latency <port> <true|false>}"
  local enabled="${2:-true}"
  local devname
  devname="$(basename "${port}")"
  local timer_path="/sys/bus/usb-serial/devices/${devname}/latency_timer"

  if [[ ! -f "${timer_path}" ]]; then
    echo "警告: ${timer_path} 不存在，跳过串口低延迟配置" >&2
    return 0
  fi

  if [[ "${enabled}" == "true" ]]; then
    echo 1 | sudo tee "${timer_path}" >/dev/null
    echo "已设置 ${port} 低延迟模式 (latency_timer=1ms)"
  else
    echo 16 | sudo tee "${timer_path}" >/dev/null
    echo "已恢复 ${port} 默认延迟 (latency_timer=16ms)"
  fi
}
