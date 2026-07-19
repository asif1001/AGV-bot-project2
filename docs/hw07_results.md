# HW-07 / SW-01 results — ODrive base bridge (odometry only)

**Date:** 2026-07-18  
**Hosts:** laptop (`ros_ws`) + rpi4 @ 192.168.100.35  
**Motion commanded:** none (`enable_motion:=false`)  
**Decision:** PASS (odometry-only bridge)

## What was verified

| Check | Result |
|-------|--------|
| Package | `agv_odrive_bridge` builds on laptop and Pi |
| Unit tests | 7 passed, 1 skipped (copyright) |
| Live encoder source | Dashboard `http://192.168.100.35:8081/api/encoders` |
| `/odom` publish | Yes — `frame_id=odom`, `child_frame_id=base_footprint` |
| Measured `/odom` rate (laptop→Pi HTTP) | ~11–12 Hz (target 30 Hz limited by remote HTTP) |
| TF `odom` → `base_footprint` | Identity while stationary |
| Motor velocities during test | `v0=0.0`, `v1=0.0` |
| HW-05 signs in node | M0=right(+fwd), M1=left(-fwd) |

## Deploy

- Synced to `/home/rpi4/rpi4_ws/src/agv_odrive_bridge`
- Built with `colcon build --packages-select agv_odrive_bridge`
- Installed and enabled `agv-odrive-bridge.service`
- Disabled legacy `agv-odom.service`

## Notes

1. `agv_odrive_base` is now the sole `/odom` publisher on `ROS_DOMAIN_ID=30`.
   Legacy `agv-odom.service` is disabled.
2. Dashboard HTTP can be slow under camera + SLAM load; bridge `http_timeout_s`
   raised to **1.0**.
3. Motion remains disabled until a deliberate lifted-wheel `/cmd_vel` test.

## Commands used

```bash
# Laptop against live Pi dashboard (safe — no motion)
ros2 launch agv_odrive_bridge agv_base.launch.py \
  enable_motion:=false \
  dashboard_url:=http://192.168.100.35:8081
```

## Next step

Lifted-wheel `enable_motion:=true` pulse — only after you confirm wheels are raised.
