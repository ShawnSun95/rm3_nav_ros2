#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"

CAN_PORT="${CAN_PORT:-can1}"
"${WORKSPACE}/src/base_driver/ranger_ros2/ranger_bringup/scripts/bringup_can2usb.bash" "${CAN_PORT}"
setup_ros
exec ros2 launch rm3_bringup base.launch.py can_port:="${CAN_PORT}"

