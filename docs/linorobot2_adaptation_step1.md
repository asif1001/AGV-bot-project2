# Linorobot2 adaptation — step 1

**Date:** 2026-07-18  
**Decision:** PASS for odometry-only bridge (see `docs/hw07_results.md`)

## What changed

Created package `src/agv_odrive_bridge`:

- Replaces micro-ROS with ODrive HTTP bridge
- Uses HW-05 motor signs
- Uses configured geometry 0.1778 m diameter / 0.3302 m track
- `enable_motion` defaults to **false**
- Gazebo package ignored via `COLCON_IGNORE` for robot builds

## Evidence

- Local colcon build + unit/lint tests green
- Live `/odom` + TF against Pi dashboard HTTP with motors at 0
- Package deployed and built on Pi (`~/rpi4_ws`)

## Safety

- Startup and shutdown always request `/api/stop`
- Stale `/cmd_vel` (>0.5 s) forces stop
- Motion remains disabled until explicitly enabled

## Remaining conflicts on Pi

Legacy `agv_wheel_odom` still owns `/odom` on `ROS_DOMAIN_ID=30` while the
dashboard SLAM stack is up. Next exclusive Pi run must pause/stop that node
before treating `agv_odrive_base` as the only odometry source.

## Next physical check

1. Stop legacy wheel odom (and preferably SLAM) on the Pi
2. Launch `agv_base.launch.py` with `enable_motion:=false` on the Pi
3. Confirm sole `/odom` publisher is `agv_odrive_base` at ~30 Hz
4. Only after wheels are raised and you confirm: `enable_motion:=true` + tiny `/cmd_vel` pulse
