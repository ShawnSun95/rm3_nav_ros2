#!/bin/bash
set -euo pipefail

# Prefer an explicitly supplied interface. Otherwise locate the gs_usb adapter,
# because Jetson's on-board mttcan normally occupies can0.
CAN_INTERFACE="${1:-}"
if [[ -z "${CAN_INTERFACE}" ]]; then
  for interface_path in /sys/class/net/can*; do
    [[ -e "${interface_path}" ]] || continue
    driver_path="$(readlink -f "${interface_path}/device/driver" 2>/dev/null || true)"
    if [[ "$(basename "${driver_path}")" == "gs_usb" ]]; then
      CAN_INTERFACE="$(basename "${interface_path}")"
      break
    fi
  done
fi

if [[ -z "${CAN_INTERFACE}" ]]; then
  echo "未找到 gs_usb CAN 适配器，请检查 USB-CAN 连接，或传入接口名（例如 can1）。" >&2
  exit 1
fi

sudo ip link set "${CAN_INTERFACE}" down 2>/dev/null || true
sudo ip link set "${CAN_INTERFACE}" type can bitrate 500000 restart-ms 100
sudo ip link set "${CAN_INTERFACE}" up

echo "已启动 ${CAN_INTERFACE}（500 kbit/s，驱动：$(basename "$(readlink -f "/sys/class/net/${CAN_INTERFACE}/device/driver")")）"
ip -details link show "${CAN_INTERFACE}"
