# HW-02 results — YDLidar `/scan`

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Motion commanded:** none  
**Decision:** PASS

## Evidence

| Check | Result |
|-------|--------|
| Service | `agv-lidar.service` active |
| Device | `/dev/ttyUSB0` (CP2102 by-id confirmed in HW-01) |
| Baud | 115200 (X3-style params) |
| Publisher | `ydlidar_ros2_driver_node` → `/scan` (`sensor_msgs/LaserScan`) |
| Frame | `laser_frame` |
| Angle | −π … +π rad |
| Range | 0.12 … 8.0 m |
| Beam count | **280** (fixed resolution) |
| Valid in-range beams | 254 / 280 (sample) |
| Measured rate | **10.79 Hz** over 6.5 s (70 samples) |
| Static TF | `base_link` → `laser_frame` at z=0.02 m (placeholder extrinsics) |

## Notes / risks (do not block HW-02)

1. Runtime params still load from legacy path  
   `/home/rpi4/rpi4_ws/src/agv-bot-project/src/ydlidar_ros2_driver/params/X3.yaml`  
   Prefer migrating to a path under the new workspace later.
2. DDS discovery requires `FASTRTPS_DEFAULT_PROFILES_FILE` (UDP-only) and `ROS_DOMAIN_ID=30`.
3. LiDAR Z/X/Y/yaw extrinsics remain unmeasured placeholders.
4. Driver log still reports `Fail to get baseplate device information!` while scanning successfully — treat as non-fatal for this unit.

## Next test

**HW-03: ESP32 compass serial only** — heading freshness, display-only, no motors.
