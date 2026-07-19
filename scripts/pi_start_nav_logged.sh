#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source /home/rpi4/rpi4_ws/install/setup.bash
export ROS_DOMAIN_ID=30

pkill -f async_slam_toolbox_node || true
pkill -f lifecycle_manager_slam || true
pkill -f agv_navigation.launch || true
sleep 2

MAP=/home/rpi4/rpi4_ws/maps/web_save_test_215347.yaml
ls -la "$MAP"

nohup ros2 launch agv_odrive_bridge agv_navigation.launch.py \
  "map:=${MAP}" > /tmp/agv_nav.log 2>&1 &
echo "NAV_PID=$!"
sleep 40

echo '==== LOG TAIL ===='
tail -120 /tmp/agv_nav.log
echo '==== NODES ===='
timeout 12 ros2 node list | tee /tmp/agv_nodes.txt
grep -iE 'amcl|controller|collision|planner|bt_nav|map_server' /tmp/agv_nodes.txt || true
echo '==== CMD TOPICS ===='
timeout 8 ros2 topic list | grep cmd_vel || true
