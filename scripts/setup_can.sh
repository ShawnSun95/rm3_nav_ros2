#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
exec "${WORKSPACE}/src/base_driver/ranger_ros2/ranger_bringup/scripts/bringup_can2usb.bash" "$@"
