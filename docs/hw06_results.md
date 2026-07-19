# HW-06 results — USB camera

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Motion commanded:** none  
**Decision:** PASS

## Evidence

| Check | Result |
|-------|--------|
| Service | `agv-camera.service` active |
| Device | `/dev/video0` (`CameraWN.AHD`) |
| Stream | `http://127.0.0.1:8080/stream` |
| Content-Type | `multipart/x-mixed-replace; boundary=frame` |
| Measured stream rate | **~19.2 JPEG frames/s** over 4 s (77 frames) |
| Measured resolution | **640 × 480** (from JPEG SOF) |
| Typical JPEG size | ~25 KB |
| ODrive during test | connected; velocities 0.0 / 0.0 |

## Method notes

1. Direct OpenCV reopen of `/dev/video0` failed because `agv-camera` already
   owns the device. That is expected and does not fail the test.
2. Authoritative proof is the live MJPEG stream used by the dashboard.
3. Camera remains **viewing-only**; not used for localization or obstacle avoidance.

## Next step

Hardware foundation tests HW-01…HW-06 are complete. Next engineering step is to
adapt linorobot2 bringup to this robot using the confirmed mapping:

- M0/axis0 = right wheel (positive = forward)
- M1/axis1 = left wheel (negative = forward)
- LiDAR `/scan` on CP2102 by-id path
- Compass display-only
