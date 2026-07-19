#!/bin/bash
# Verify the canonical boot stack topics/nodes (run on the Pi).
set -eo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source /home/rpi4/rpi4_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=30

echo "=== systemd ==="
for s in pi-sensor-dashboard agv-camera agv-lidar agv-mapping-stack; do
  printf '%-28s %s\n' "$s" "$(systemctl is-active "$s" 2>/dev/null || echo missing)"
done
echo
echo "=== legacy (should be inactive/absent) ==="
for s in agv-odom agv-slam agv-odrive-bridge; do
  printf '%-28s %s\n' "$s" "$(systemctl is-enabled "$s" 2>/dev/null || echo absent) / $(systemctl is-active "$s" 2>/dev/null || echo inactive)"
done
echo
echo "=== required topics (must have >=1 publisher) ==="
fail=0
for t in /odom /scan /map /tf /tf_static /cmd_vel /robot_description; do
  info=$(timeout 8 ros2 topic info "$t" 2>/dev/null || true)
  pubs=$(echo "$info" | awk '/Publisher count:/{print $3}')
  pubs=${pubs:-0}
  if [[ "$pubs" -ge 1 ]]; then
    echo "OK  $t  publishers=$pubs"
  else
    echo "FAIL $t  publishers=$pubs"
    fail=1
  fi
done
echo
echo "=== ports ==="
for p in 8080 8081 8090; do
  if ss -tln | grep -q ":$p "; then echo "OK  :$p listening"; else echo "FAIL :$p"; fail=1; fi
done
echo
echo "=== no orphan Nav2 at boot ==="
orphans=$(pgrep -af 'nav2_map_server/map_server|/lib/nav2_amcl/|agv_navigation.launch.py' 2>/dev/null | grep -Ev 'pgrep|pi_verify|pi_kill' || true)
if [[ -n "$orphans" ]]; then
  echo "FAIL orphan Nav2/map_server still running:"
  echo "$orphans"
  fail=1
else
  echo "OK  no orphan Nav2 processes"
fi
exit "$fail"
