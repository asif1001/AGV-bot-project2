#!/usr/bin/env bash
# HW-02: LiDAR scan health only. Never commands motors.
set -euo pipefail

echo "=== HW-02 YDLidar /scan health ==="
echo "host=$(hostname) date=$(date -Is)"
echo

PORT_BY_ID='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
PORT_FALLBACK='/dev/ttyUSB0'

if [[ -e "$PORT_BY_ID" ]]; then
  PORT="$PORT_BY_ID"
elif [[ -e "$PORT_FALLBACK" ]]; then
  PORT="$PORT_FALLBACK"
else
  echo "FAIL: LiDAR serial port missing"
  exit 1
fi

echo "port=$PORT"
ls -l "$PORT" || true
echo

# Prefer existing ROS 2 env on Pi
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
else
  echo "FAIL: /opt/ros/jazzy/setup.bash missing"
  exit 1
fi

for ws in /home/rpi4/rpi4_ws /home/rpi4/ros_ws /home/asif/ros_ws; do
  if [[ -f "$ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$ws/install/setup.bash"
    echo "sourced workspace: $ws"
    break
  fi
done

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo

echo "--- existing /scan publishers (if any) ---"
timeout 8 ros2 topic info /scan -v 2>/dev/null || echo "no /scan yet"
echo

echo "--- check driver package ---"
ros2 pkg prefix ydlidar_ros2_driver 2>/dev/null || echo "ydlidar_ros2_driver not in ROS path"

echo
echo "=== HW-02 probe complete (no motors) ==="
