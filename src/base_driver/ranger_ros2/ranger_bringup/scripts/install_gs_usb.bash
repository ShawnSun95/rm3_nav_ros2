#!/usr/bin/env bash

set -Eeuo pipefail

readonly SUPPORTED_KERNEL="5.15.148-tegra"
readonly SUPPORTED_L4T="36.4.3"
readonly SOURCE_URL="https://developer.nvidia.com/downloads/embedded/l4t/r36_release_v4.3/sources/public_sources.tbz2"

KERNEL_RELEASE="$(uname -r)"
KERNEL_BUILD_DIR="$(readlink -f "/lib/modules/${KERNEL_RELEASE}/build" 2>/dev/null || true)"
L4T_VERSION="$(dpkg-query -W -f='${Version}' nvidia-l4t-core 2>/dev/null | cut -d- -f1 || true)"
WORK_DIR="${GS_USB_BUILD_DIR:-${HOME}/.cache/gs_usb-${SUPPORTED_L4T}}"
PUBLIC_SOURCES="${WORK_DIR}/public_sources.tbz2"
KERNEL_ARCHIVE="${WORK_DIR}/kernel_src.tbz2"
KERNEL_SOURCES="${WORK_DIR}/kernel-src"
MODULE_DIR="${WORK_DIR}/module"

log() {
  printf '[gs_usb] %s\n' "$*"
}

die() {
  printf '[gs_usb] ERROR: %s\n' "$*" >&2
  exit 1
}

require_command() {
  command -v "$1" >/dev/null 2>&1 || die "缺少命令 '$1'，请先安装依赖。"
}

download_sources() {
  if [[ -s "${PUBLIC_SOURCES}" ]]; then
    log "复用已下载的 ${PUBLIC_SOURCES}"
    return
  fi

  log "下载 Jetson Linux ${SUPPORTED_L4T} 官方内核源码（文件较大，请耐心等待）..."
  if command -v wget >/dev/null 2>&1; then
    wget --continue --output-document="${PUBLIC_SOURCES}" "${SOURCE_URL}"
  elif command -v curl >/dev/null 2>&1; then
    curl --fail --location --continue-at - --output "${PUBLIC_SOURCES}" "${SOURCE_URL}"
  else
    die "需要 wget 或 curl 才能下载源码。"
  fi
}

extract_gs_usb_source() {
  if [[ ! -s "${KERNEL_ARCHIVE}" ]]; then
    log "从公共源码包提取 kernel_src.tbz2..."
    tar -xjf "${PUBLIC_SOURCES}" -C "${WORK_DIR}" \
      --strip-components=2 Linux_for_Tegra/source/kernel_src.tbz2
  fi

  if ! find "${KERNEL_SOURCES}" -type f -path '*/drivers/net/can/usb/gs_usb.c' \
      -print -quit 2>/dev/null | grep -q .; then
    log "提取内核源码..."
    rm -rf "${KERNEL_SOURCES}"
    mkdir -p "${KERNEL_SOURCES}"
    tar -xjf "${KERNEL_ARCHIVE}" -C "${KERNEL_SOURCES}"
  fi

  GS_USB_SOURCE="$(find "${KERNEL_SOURCES}" -type f \
    -path '*/drivers/net/can/usb/gs_usb.c' -print -quit)"
  [[ -n "${GS_USB_SOURCE}" ]] || die "源码包中没有找到 gs_usb.c。"
}

build_module() {
  log "编译 gs_usb.ko..."
  rm -rf "${MODULE_DIR}"
  mkdir -p "${MODULE_DIR}"
  cp "${GS_USB_SOURCE}" "${MODULE_DIR}/gs_usb.c"
  printf 'obj-m += gs_usb.o\n' >"${MODULE_DIR}/Makefile"

  make -C "${KERNEL_BUILD_DIR}" M="${MODULE_DIR}" modules
  [[ -s "${MODULE_DIR}/gs_usb.ko" ]] || die "编译完成，但没有生成 gs_usb.ko。"

  MODULE_VERMAGIC="$(modinfo -F vermagic "${MODULE_DIR}/gs_usb.ko")"
  [[ "${MODULE_VERMAGIC}" == "${KERNEL_RELEASE} "* ]] || \
    die "模块 vermagic 不匹配：${MODULE_VERMAGIC}"
}

install_module() {
  local destination="/lib/modules/${KERNEL_RELEASE}/updates/extra/gs_usb.ko"

  log "安装模块到 ${destination}（需要 sudo）..."
  sudo install -D -m 0644 "${MODULE_DIR}/gs_usb.ko" "${destination}"
  sudo depmod -a "${KERNEL_RELEASE}"
  sudo modprobe can
  sudo modprobe can_raw
  sudo modprobe can_dev
  sudo modprobe gs_usb
}

main() {
  [[ "$(id -u)" -ne 0 ]] || die "请以普通用户运行，脚本会在安装时调用 sudo。"
  [[ "${KERNEL_RELEASE}" == "${SUPPORTED_KERNEL}" ]] || \
    die "当前内核是 ${KERNEL_RELEASE}，脚本只支持 ${SUPPORTED_KERNEL}。"
  [[ "${L4T_VERSION}" == "${SUPPORTED_L4T}" ]] || \
    die "当前 L4T 是 ${L4T_VERSION:-未知}，脚本只支持 ${SUPPORTED_L4T}。"
  [[ -d "${KERNEL_BUILD_DIR}" ]] || \
    die "缺少当前内核头文件，请安装 nvidia-l4t-kernel-headers。"
  [[ -s "${KERNEL_BUILD_DIR}/Module.symvers" ]] || \
    die "内核头文件目录缺少 Module.symvers。"

  require_command make
  require_command gcc
  require_command tar
  require_command bzip2
  require_command modinfo
  require_command sudo

  mkdir -p "${WORK_DIR}"
  download_sources
  extract_gs_usb_source
  build_module
  install_module

  log "安装成功。重新插拔 USB-CAN 后运行：ip -details link show type can"
  log "USB-CAN 可能显示为 can1，因为 Jetson 原生 CAN 已占用 can0。"
}

main "$@"
