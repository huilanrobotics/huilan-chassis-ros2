#!/usr/bin/env bash
# Bring up a 500 kbps Linux SocketCAN interface (can0) for HUILAN ROBOT chassis bench diagnostics.
# Usage: sudo ./bringup_can0.sh [can_interface] [bitrate]

set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-500000}"
TXQLEN="${3:-1000}"

echo "[HUILAN] Configuring ${IFACE} at ${BITRATE} bps (txqueuelen=${TXQLEN})..."
ip link set "${IFACE}" down 2>/dev/null || true
ip link set "${IFACE}" type can bitrate "${BITRATE}" restart-ms 100
ip link set "${IFACE}" txqueuelen "${TXQLEN}"
ip link set "${IFACE}" up

echo "[HUILAN] Interface status:"
ip -details -statistics link show "${IFACE}"
echo "[HUILAN] Done. Verify live 500 kbps frames with: candump -t d -e ${IFACE}"
