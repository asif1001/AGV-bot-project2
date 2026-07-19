#!/bin/bash
set -e
# Kill orphaned nav stacks, rebuild, restart mapping web, start ONE nav instance.
source /opt/ros/jazzy/setup.bash
source /home/rpi4/rpi4_ws/install/setup.bash
export ROS_DOMAIN_ID=30

for p in agv_navigation.launch nav2_amcl nav2_controller nav2_planner \
         nav2_bt_navigator nav2_behaviors nav2_waypoint_follower \
         nav2_collision_monitor lifecycle_manager_navigation \
         lifecycle_manager_safety costmap_filter_info_server; do
  pkill -f "$p" || true
done
sleep 2

sudo systemctl restart agv-mapping-stack
sleep 20
systemctl is-active agv-mapping-stack
curl -s -m 5 http://127.0.0.1:8090/api/status >/dev/null && echo web_ok

# Start nav via API
curl -s -m 10 -X POST http://127.0.0.1:8090/api/nav/start \
  -H 'Content-Type: application/json' \
  -d '{"map":"web_save_test_215347"}'
echo
echo Waiting 90s for Nav2 bringup on Pi...
sleep 90
echo === status ===
curl -s -m 5 http://127.0.0.1:8090/api/nav/status
echo
echo === nodes ===
timeout 15 ros2 node list 2>/dev/null | grep -iE 'amcl|controller|collision|planner|bt_nav|map_server' || true
echo === cmd topics ===
timeout 10 ros2 topic list 2>/dev/null | grep cmd_vel || true
echo === log tail ===
tail -40 /tmp/agv_nav.log 2>/dev/null || true
