# HW-09 results — lifted-wheel `/cmd_vel` direction test

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Wheels:** raised  
**Decision:** PASS (command path + HW-05 direction signs)

## Evidence

| Check | Result |
|-------|--------|
| Direct `/api/drive` forward | `v0≈+0.31`, `v1≈-0.21` (right forward / left forward) |
| Bridge `enable_motion:=true` | Confirmed in log |
| `/cmd_vel` accepted | Logged `linear=0.080` / `angular=±0.350` |
| Forward pulse encoder deltas | `Δa0≈+0.38`, `Δa1≈-0.39` (matches HW-05) |
| CW pulse | Raw velocities negative on both axes |
| Restored service | `agv-odrive-bridge.service` back with `enable_motion=false` |

## Notes

1. `ros2 topic pub` alone was unreliable for discovery timing; a short Python
   publisher connected cleanly (`subscription_count=1`).
2. Launch boolean parsing was hardened so string `"false"` cannot enable motion.
3. Residual encoder velocity can linger briefly after `/api/stop`; wait before
   judging zero.

## Safety after test

Motion is disabled again. Do not lower the robot onto the floor until you are
ready for the measured 1 m / 360° calibration procedure.
