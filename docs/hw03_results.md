# HW-03 results — ESP32 compass

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Motion commanded:** none  
**Decision:** PASS

## Evidence

| Check | Result |
|-------|--------|
| Port | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A46089667-if00` → `ttyACM1` |
| Baud | 115200 |
| Owner | Dashboard process (`python3`, PID held the serial port) |
| Firmware | V2 |
| Live API | `GET http://127.0.0.1:8081/api/compass` |
| Freshness | 10 samples; max age **0.06 s** |
| Heading | ~256.7°–257.3° (robot stationary) |
| Direction | W |
| Status | `ok=true`, `active=true` |

### Serial JSON format (confirmed)

```json
{
  "type": "robot_heading",
  "ok": true,
  "heading": 257.33,
  "direction": "W",
  "raw_x": -139,
  "raw_y": -631,
  "raw_z": 827,
  "status": 25,
  "timestamp_ms": 26509
}
```

## Method note

Direct exclusive serial open was not used for the pass criterion because the
dashboard already owned `/dev/ttyACM1`. Freshness was verified through the
existing compass reader API, which is the live consumer of the serial stream.

## Policy

Compass remains **display-only**. Do not feed it into odometry, SLAM, AMCL, or
Nav2 until a separate calibration/fusion phase is approved.

## Next test

**HW-04: ODrive telemetry** — wheels raised preferred; read serial/voltage/states/encoders; command `input_vel = 0` only (no motion).
