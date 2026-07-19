# HW-04 results — ODrive telemetry (zero-only)

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Motion commanded:** none (zero / stop only)  
**Decision:** PASS

## Evidence

| Check | Result |
|-------|--------|
| Connected | true |
| Serial | `35588931532107` |
| Bus voltage | ~41.6 V |
| Axis 0 state | 8 (closed-loop control) |
| Axis 1 state | 8 (closed-loop control) |
| Motors calibrated | true / true |
| Encoders ready | true / true |
| Encoder units | turns (`encoder.pos_estimate`) |
| CPR | 90 / 90 (estimator config only) |
| Positions | a0≈0.511 turns, a1≈0.300 turns |
| Velocities after stop | 0.0 / 0.0 turns/s |
| Zero command | `/api/stop` then `/api/drive` with linear=0, angular=0 |

## Confirmed data contract

- Position: float, **turns**
- Velocity: float, **turns/s**
- Bus voltage: float, **volts**
- Do **not** scale `pos_estimate` by CPR again

## Safety note

This test only verified telemetry and zero-velocity hold. It does **not** prove
left/right wheel direction signs. That is HW-05 and requires raised wheels plus
low-speed nonzero commands.

## Next test

**HW-05: Wheel direction** — wheels raised; test left+/left-/right+/right- at low
speed; confirm stop returns to zero.
