#!/usr/bin/env bash

set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/common.sh"
setup_ros
exec ros2 launch rm3_bringup sensors.launch.py start_lidar:=true start_bynav:=false

