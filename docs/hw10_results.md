# HW-10 results — floor odometry calibration

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Geometry used:** diameter 0.1778 m, separation 0.3302 m  
**Motion restored after each run:** `enable_motion=false`

## 1 m straight

| Field | Value |
|-------|-------|
| Command | `linear.x=0.05` until odom ≈ 0.97 m, then stop |
| Final odom distance | **1.0511 m** |
| Yaw drift | 2.10° |
| Encoder deltas | Δa0≈+1.89, Δa1≈−1.87 |
| Operator report | Stopped correctly at the recorded odom mark |

**Decision so far:** diameter appears usable pending formal multi-trial average.

## +360° spin attempt 1 (invalid)

| Field | Value |
|-------|-------|
| Final odom yaw | 385.49° |
| Operator report | physically more than 360° |
| Note | Later found **multiple orphan `agv_odrive_base` publishers** |

## +360° spin attempt 2 (invalid)

Corrupted by duplicate `/odom` publishers (4 bridge processes). Discarded.

## +360° spin attempt 3 (clean)

| Field | Value |
|-------|-------|
| Cleanup | Killed orphan bridges; verified publisher count = 1 |
| Profile | 0.20 → 0.10 → 0.05 rad/s, stop trigger 348° |
| Final odom yaw | **354.66°** |
| Center drift | **0.004 m** |
| Encoder deltas | Δa0≈+1.84, Δa1≈+1.83 |
| Operator report | pending |

## LiDAR-referenced calibration (authoritative)

Method: capture `/scan` before rotation, spin until odom ≈ 360°, capture `/scan`
after stop, cross-correlate the two scans to recover the true physical rotation.
Compass read as an independent advisory cross-check.

| Config sep | odom | physical (LiDAR) | physical (compass) | implied true sep |
|-----------:|-----:|-----------------:|-------------------:|-----------------:|
| 0.3302 | 368.5° | 352.1° | 350.3° | 0.346 m |
| 0.3465 | 365.4° | 369.9° | 372.3° | 0.342 m |
| **0.3440** | **366.1°** | **367.4°** | **368.3°** | ~0.343 m |

**Accepted `wheel_separation_m = 0.3440`.** Final rotation error ~1–2°
(<0.6%), below LiDAR beam resolution (1.34°/beam).

## Straight-line calibration (LiDAR wall method)

Method: face a flat wall, record the forward-beam range, drive forward, record
the range again. Range change = true translation, compared to odom.

| Config diameter | odom | physical (LiDAR wall) | implied true diameter |
|----------------:|-----:|----------------------:|----------------------:|
| 0.1778 | 0.6043 m | 0.5795 m | 0.1705 m |
| 0.1705 | 0.5987 m | 0.6070 m | 0.1729 m |
| 1 m floor tape | 1.0511 m | ~1.000 m | 0.1692 m |

**Accepted `wheel_diameter_m = 0.1710`** (mean of the three). Residual
straight-line error ~1.4%, within LiDAR range noise.

## Final calibrated geometry (deployed on Pi)

- `wheel_diameter_m: 0.1710`
- `wheel_separation_m: 0.3440`
- Source of truth: `src/agv_odrive_bridge/config/odrive_base.yaml`
- Verified bridge starts with these values, `motion_enabled=False` (safe),
  single `/odom` publisher, motors at 0.

Both remaining sub-2% residuals are below the LiDAR sensor's own resolution and
are corrected online by SLAM/AMCL scan matching. Floor calibration complete.
