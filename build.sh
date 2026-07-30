#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="${WORKSPACE:-${SCRIPT_DIR}}"
ROS_DISTRO="${ROS_DISTRO:-humble}"

if [[ "${EUID}" -eq 0 ]]; then
  SUDO=()
else
  SUDO=(sudo)
fi

run_apt_install() {
  "${SUDO[@]}" apt-get update
  "${SUDO[@]}" apt-get install -y --no-install-recommends "$@"
}

install_bundled_debs_if_needed() {
  local deb_dir="${WORKSPACE}/src/bynav_ros2_driver/dependencies/${ROS_DISTRO}"
  [[ -d "${deb_dir}" ]] || return 0

  local missing=()
  dpkg -s "ros-${ROS_DISTRO}-gps-msgs" >/dev/null 2>&1 || missing+=("${deb_dir}"/ros-"${ROS_DISTRO}"-gps-msgs_*.deb)
  dpkg -s "ros-${ROS_DISTRO}-nmea-msgs" >/dev/null 2>&1 || missing+=("${deb_dir}"/ros-"${ROS_DISTRO}"-nmea-msgs_*.deb)
  dpkg -s libgeographic-dev >/dev/null 2>&1 || missing+=("${deb_dir}"/libgeographic*.deb)

  if [[ "${#missing[@]}" -gt 0 ]]; then
    echo "Installing bundled Bynav/NovAtel deb dependencies..."
    "${SUDO[@]}" apt-get install -y "${missing[@]}"
  fi
}

echo "Workspace: ${WORKSPACE}"
echo "ROS distro: ${ROS_DISTRO}"

if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  echo "ROS 2 ${ROS_DISTRO} was not found under /opt/ros/${ROS_DISTRO}."
  echo "Please install ROS 2 ${ROS_DISTRO} first, then run this script again."
  exit 1
fi

run_apt_install \
  build-essential \
  can-utils \
  cmake \
  git \
  gnome-terminal \
  python3-colcon-common-extensions \
  python3-pip \
  python3-rosdep \
  python3-vcstool \
  libboost-all-dev \
  libasio-dev \
  libeigen3-dev \
  libgeographic-dev \
  libomp-dev \
  libpcap-dev \
  libpcl-dev \
  libyaml-cpp-dev \
  "ros-${ROS_DISTRO}-controller-manager" \
  "ros-${ROS_DISTRO}-diagnostic-msgs" \
  "ros-${ROS_DISTRO}-gps-msgs" \
  "ros-${ROS_DISTRO}-navigation2" \
  "ros-${ROS_DISTRO}-nav2-bringup" \
  "ros-${ROS_DISTRO}-nav2-mppi-controller" \
  "ros-${ROS_DISTRO}-nmea-msgs" \
  "ros-${ROS_DISTRO}-pcl-conversions" \
  "ros-${ROS_DISTRO}-pcl-ros" \
  "ros-${ROS_DISTRO}-rmw-cyclonedds-cpp" \
  "ros-${ROS_DISTRO}-rosidl-default-generators" \
  "ros-${ROS_DISTRO}-rviz2" \
  "ros-${ROS_DISTRO}-spatio-temporal-voxel-layer" \
  "ros-${ROS_DISTRO}-tf2-eigen" \
  "ros-${ROS_DISTRO}-tf2-geometry-msgs" \
  "ros-${ROS_DISTRO}-tf2-ros"

install_bundled_debs_if_needed

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  echo "Initializing rosdep..."
  "${SUDO[@]}" rosdep init || true
fi

source "/opt/ros/${ROS_DISTRO}/setup.bash"
rosdep update
rosdep install --from-paths "${WORKSPACE}/src" --ignore-src -r -y \
  --rosdistro "${ROS_DISTRO}" \
  --skip-keys "async_port asio geographiclib libpcl-all-dev"

cd "${WORKSPACE}"
colcon build \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo
echo "Build finished."
echo "Run: source ${WORKSPACE}/install/setup.bash"
