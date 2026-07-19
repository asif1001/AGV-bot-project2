#!/bin/bash
# Publish forward on cmd_vel_nav for 12s while recording cmd_vel output.
# User should wave a hand ~20cm in front of LiDAR during seconds 4-10.
source /opt/ros/jazzy/setup.bash
source /home/rpi4/rpi4_ws/install/setup.bash
export ROS_DOMAIN_ID=30

rm -f /tmp/cv_out.txt /tmp/cms_out.txt
timeout 16 ros2 topic echo /cmd_vel --field linear.x > /tmp/cv_out.txt 2>/dev/null &
E1=$!
timeout 16 ros2 topic echo /collision_monitor_state > /tmp/cms_out.txt 2>/dev/null &
E2=$!
sleep 1
# 12 seconds of forward command
timeout 12 ros2 topic pub /cmd_vel_nav geometry_msgs/msg/Twist \
  "{linear: {x: 0.12}, angular: {z: 0.0}}" -r 10 >/dev/null 2>&1 &
PUB=$!
echo "PUBLISHING forward 0.12 m/s on cmd_vel_nav for 12s"
echo ">>> NOW: hold hand ~20cm in FRONT of LiDAR for a few seconds <<<"
sleep 13
kill $PUB 2>/dev/null || true
wait $E1 $E2 2>/dev/null || true

echo "=== cmd_vel linear.x samples (should drop to 0 when blocked) ==="
wc -l /tmp/cv_out.txt
# summarize unique values
sort -u /tmp/cv_out.txt | head -20
echo "=== collision_monitor_state (first 40 lines) ==="
head -40 /tmp/cms_out.txt
