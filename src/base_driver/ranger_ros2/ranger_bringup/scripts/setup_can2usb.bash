#!/bin/bash
set -euo pipefail

# First-time dependency setup. Interface configuration is delegated to the
# regular bring-up script, which detects gs_usb even when it is named can1.
sudo modprobe gs_usb
sudo apt install -y can-utils

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
"${SCRIPT_DIR}/bringup_can2usb.bash" "${1:-}"
