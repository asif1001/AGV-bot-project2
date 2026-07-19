# AGV ODrive bridge for linorobot2

This package replaces linorobot2's micro-ROS Teensy base with the physical
Raspberry Pi + ODrive hoverboard drive.

## Confirmed motor map (HW-05)

| Axis | Connector | Wheel | Forward command |
|------|-----------|-------|-----------------|
| 0 | M0 | Right | Positive turns/s |
| 1 | M1 | Left | Negative turns/s |

## What it does

- Reads ODrive encoders through the existing dashboard HTTP API
- Publishes `/odom` and `odom` → `base_footprint` TF
- Subscribes to `/cmd_vel`
- Stops on `/cmd_vel` timeout (0.5 s)
- Defaults to `enable_motion:=false` (odometry only)

## Local build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros_ws
colcon build --packages-select agv_odrive_bridge
source install/setup.bash
```

## Odometry-only bringup on the Pi

Keep wheels raised for the first run.

```bash
# Dashboard must be running (owns ODrive USB).
ros2 launch agv_odrive_bridge agv_base.launch.py enable_motion:=false
```

Verify:

```bash
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

## Enable motion later (lifted wheels first)

```bash
ros2 launch agv_odrive_bridge agv_base.launch.py enable_motion:=true
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

Always publish zero or wait for the 0.5 s timeout stop.

## Pi note

Legacy `agv_wheel_odom` may already publish `/odom` on `ROS_DOMAIN_ID=30`.
Stop it before treating this bridge as the sole odometry source.

## Not done yet

- Exclusive Pi ownership of `/odom` (stop legacy wheel odom)
- Lifted-wheel `enable_motion:=true` pulse
- On-floor 1 m / 360° odometry calibration
- URDF geometry overlay matching 7 in / 13 in wheels
- Full linorobot2 SLAM/Nav2 integration with this base
- Hardwired emergency stop
