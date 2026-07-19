# HW-08 results — description, LiDAR, and integrated TF

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Motion commanded:** none  
**Decision:** PARTIAL PASS — frame tree works; physical extrinsics still require measurement

## Evidence

| Check | Result |
|-------|--------|
| Description package | `agv_description` built on laptop and Pi |
| Active odometry owner | `agv_odrive_base` only |
| Active static-TF owner | `robot_state_publisher` only |
| LiDAR driver | Active using stable CP2102 by-id path |
| Scan frame | `laser_frame` |
| Frame chain | `odom → base_footprint → base_link → laser_frame` |
| Configured wheel radius | 0.0889 m |
| Configured wheel separation | 0.3302 m |
| Motor velocities | `v0=0.0`, `v1=0.0` |

## Persistent services

- `agv-odrive-bridge.service`: enabled, motion disabled
- `agv-lidar.service`: enabled, uses verified package parameters
- `agv-odom.service`: disabled

## Required physical measurements

The current `base_link → laser_frame` transform remains the documented
placeholder `(x=0, y=0, z=0.02 m, yaw=0)`. Measure:

1. LiDAR center X from the drive-axle midpoint
2. LiDAR center Y (positive left)
3. LiDAR center Z
4. LiDAR zero-angle yaw relative to robot-forward
5. Chassis length and width for the Nav2 footprint

## Next step

With wheels physically raised, run a tiny forward and positive-yaw `/cmd_vel`
test to validate the command path and REP-103 direction signs.
