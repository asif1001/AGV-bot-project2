#!/bin/bash
# Remove legacy AGV systemd units that conflict with agv-mapping-stack.
# Run on the Pi with sudo.
set -euo pipefail

LEGACY=(agv-odom.service agv-slam.service agv-odrive-bridge.service)

for unit in "${LEGACY[@]}"; do
  echo "=== $unit ==="
  systemctl stop "$unit" 2>/dev/null || true
  systemctl disable "$unit" 2>/dev/null || true
  systemctl mask "$unit" 2>/dev/null || true
  rm -f "/etc/systemd/system/$unit" \
        "/etc/systemd/system/${unit}.legacy-disabled" \
        "/lib/systemd/system/$unit"
  echo "removed (masked if unit name still referenced)"
done

systemctl daemon-reload
echo
echo "Remaining agv/pi units:"
systemctl list-unit-files 'agv*' 'pi-*' 2>/dev/null | grep -v '^$' || true
echo
echo "Done. Boot stack should be: dashboard + camera + lidar + mapping-stack."
