# HW-01 results — Raspberry Pi USB inventory

**Date:** 2026-07-18  
**Host:** rpi4 @ 192.168.100.35  
**Motion commanded:** none  
**Decision:** PASS

## Evidence

| Device | Stable path | Kernel node | Permission |
|--------|-------------|-------------|------------|
| ODrive v3.6 | `/dev/serial/by-id/usb-ODrive_Robotics_ODrive_3.6_CDC_Interface_205E319F354B-if00` | `/dev/ttyACM0` | `root:dialout` 0660 |
| ESP32/CH340 | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A46089667-if00` | `/dev/ttyACM1` | `root:dialout` 0660 |
| YDLidar CP2102 | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` | `/dev/ttyUSB0` | `root:dialout` 0660 |
| Camera | (UVC `CameraWN.AHD`) | `/dev/video0` (+ video1…) | `root:video` |

User `rpi4` is in `dialout` and `video`.

USB IDs observed:

- `1209:0d32` ODrive Robotics ODrive v3
- `1a86:55d3` QinHeng USB Single Serial (ESP32)
- `10c4:ea60` Silicon Labs CP210x (LiDAR)
- `2ce3:3894` CameraWN.AHD

## Authoritative paths for future software

Always prefer the `/dev/serial/by-id/...` paths above. Do not hard-code `ttyACM0`/`ttyACM1` alone.

## Next test

**HW-02: YDLidar `/scan` only** — install/use driver if needed, measure rate and frame, no motor commands.
