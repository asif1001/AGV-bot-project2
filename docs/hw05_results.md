# HW-05 results — ODrive calibration and wheel direction

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Safety condition:** both wheels raised; motor-power disconnect available  
**Decision:** PASS

## Calibration evidence

Full ODrive calibration was run sequentially, M0 then M1. It was repeated once
after a cooling interval at the operator's request.

- Axis 0/M0: calibration passed, no reported errors.
- Axis 1/M1: calibration passed, no reported errors.
- Both motors report `is_calibrated=true`.
- Both Hall encoders report `is_ready=true`.
- Both axes returned to closed-loop state 8.
- Final encoder velocities were 0.0 turns/s.
- Both wheels were physically observed moving during calibration.

Calibration is intentionally sequential. Running both 8 A calibration routines
simultaneously is prohibited because it can cause bus-voltage sag and unsafe
combined motion.

## Authoritative motor mapping

| ODrive axis/output | Physical wheel | Forward raw command | Reverse raw command |
|---|---|---:|---:|
| axis0 / M0 | Right | Positive | Negative |
| axis1 / M1 | Left | Negative | Positive |

The existing dashboard's internal LEFT/RIGHT labels are reversed. Do not copy
those labels into the new linorobot2 integration.

## Direction-test evidence

Each wheel was tested independently at 0.20 turns/s for two seconds, followed
by an explicit stop.

- M0/right positive: physically forward; encoder delta +0.4108 turns.
- M0/right negative: physically reverse; encoder delta -0.3886 turns.
- M1/left negative: physically forward; encoder delta -0.4003 turns.
- M1/left positive: physically reverse; encoder delta +0.3890 turns.
- The non-commanded axis remained at zero delta in every isolated test.
- Both measured velocities returned to 0.0 turns/s after every stop.

## Encoder signs for forward-positive wheel odometry

- Right/M0/axis0 encoder sign: `+1`
- Left/M1/axis1 encoder sign: `-1`

## Remaining limitation

This test validates lifted-wheel calibration and direction only. It does not
validate wheel diameter, effective wheel separation, ground traction,
one-metre distance, rotation angle, odometry scale, or motion safety on the
floor.
