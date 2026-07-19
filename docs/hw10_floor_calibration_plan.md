# Floor odometry calibration procedure (HW-10)

Use this only after HW-09 lifted-wheel PASS.

## Before lowering the robot

1. Keep `agv-odrive-bridge.service` at `enable_motion:=false` until the floor
   test launch is intentionally started.
2. Clear a straight ≥1.5 m path and a ≥1.5 m open radius for spin tests.
3. Mark tape on the floor:
   - start line
   - 1.000 m finish line
   - robot center reference mark under the axle midpoint
4. Have a phone/stopwatch and a notepad ready.

## Lower wheels now

Lower the robot onto the floor, power stays on, dashboard stays running.
Confirm both wheels touch and casters roll freely.

## What we will measure

| Test | Command | Pass criteria |
|------|---------|---------------|
| Straight 1 m | slow forward until odom reports ~1.0 m | tape distance within ±5% (0.95–1.05 m) |
| Spin +360° | slow positive yaw until odom yaw ≈ +2π | physical heading within ±10° |
| Spin −360° | slow negative yaw until odom yaw ≈ −2π | physical heading within ±10° |

If distance is short/long, adjust `wheel_diameter_m`.  
If yaw is under/over, adjust `wheel_separation_m`.

## During the run (I will drive it)

I will temporarily enable motion, drive the measured moves, stop, and restore
motion-disabled mode. Stay clear of the robot; keep a hand near power disconnect.

## After calibration

1. Record final diameter / separation in `hardware_rebuild_reference.json`
2. Only then start SLAM mapping
3. Then AMCL + Nav2
