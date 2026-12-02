#!/usr/bin/env bash
# Configure one SocketCAN interface for OmniPicker 3 CAN FD. Requires root.
# Usage: sudo ./scripts/enable_canfd.sh can1 [arb_bitrate] [data_bitrate]
set -euo pipefail

IFACE="${1:-}"
ARB_BITRATE="${2:-1000000}"
DATA_BITRATE="${3:-5000000}"

if [ "${EUID}" -ne 0 ]; then
  echo "请以 root 执行: $0 <can_interface> [arb_bitrate] [data_bitrate]" >&2
  exit 1
fi
if [ -z "${IFACE}" ]; then
  echo "用法: $0 <can_interface> [arb_bitrate] [data_bitrate]" >&2
  exit 1
fi
if ! ip -details link show "${IFACE}" >/dev/null 2>&1; then
  echo "CAN 接口不存在: ${IFACE}" >&2
  exit 1
fi

ip link set "${IFACE}" down
ip link set "${IFACE}" type can \
  fd on \
  bitrate "${ARB_BITRATE}" \
  dbitrate "${DATA_BITRATE}" \
  sample-point 0.8 \
  dsample-point 0.75
ip link set "${IFACE}" up

echo "${IFACE} 已启用为 CAN FD ${ARB_BITRATE}/${DATA_BITRATE} bit/s。"
ip -details -statistics link show "${IFACE}"
