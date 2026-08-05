#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros

BYNAV_PORT="${BYNAV_PORT:-/dev/ttyUSB0}"
BYNAV_BAUD="${BYNAV_BAUD:-460800}"
BYNAV_IMU_RATE="${BYNAV_IMU_RATE:-125}"
BYNAV_LOW_LATENCY="${BYNAV_LOW_LATENCY:-true}"

setup_serial_low_latency "${BYNAV_PORT}" "${BYNAV_LOW_LATENCY}"

exec ros2 launch rm3_bringup sensors.launch.py \
  start_lidar:=false start_bynav:=true \
  bynav_port:="${BYNAV_PORT}" bynav_baud:="${BYNAV_BAUD}" \
  bynav_imu_rate:="${BYNAV_IMU_RATE}"

