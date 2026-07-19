#!/usr/bin/env bash
# HW-01: Read-only USB/serial/video inventory. Never commands motors.
set -euo pipefail

echo "=== HW-01 Raspberry Pi device inventory ==="
echo "host=$(hostname) user=$(whoami) date=$(date -Is)"
echo

echo "--- dialout membership ---"
id
groups | tr ' ' '\n' | grep -x dialout || echo "WARNING: user not in dialout"

echo
echo "--- /dev/serial/by-id ---"
if [[ -d /dev/serial/by-id ]]; then
  ls -l /dev/serial/by-id
else
  echo "No /dev/serial/by-id directory"
fi

echo
echo "--- ttyACM / ttyUSB ---"
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "No ttyACM/ttyUSB devices"

echo
echo "--- video ---"
ls -l /dev/video* 2>/dev/null || echo "No /dev/video* devices"

echo
echo "--- USB tree (filtered) ---"
lsusb || true

echo
echo "--- expected mapping (from hardware_rebuild_reference.json) ---"
echo "ODrive  -> often /dev/ttyACM0"
echo "ESP32   -> by-id CH340 or /dev/ttyACM1"
echo "LiDAR   -> /dev/ttyUSB0 (CP2102)"
echo "Camera  -> /dev/video0"

echo
echo "=== HW-01 complete (read-only) ==="
