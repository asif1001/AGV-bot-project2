#!/usr/bin/env python3
"""HW-06: Camera stream probe. No motors."""

from __future__ import annotations

import json
import time
import urllib.error
import urllib.request

STREAM_URL = 'http://127.0.0.1:8080/stream'
STATUS_URL = 'http://127.0.0.1:8081/api/status'
SAMPLE_SECONDS = 4.0


def probe_stream() -> dict:
    req = urllib.request.Request(STREAM_URL, method='GET')
    started = time.monotonic()
    frames = 0
    first_jpeg_len = 0
    content_type = ''
    with urllib.request.urlopen(req, timeout=6) as resp:
        content_type = resp.headers.get('Content-Type', '')
        buf = b''
        while time.monotonic() - started < SAMPLE_SECONDS:
            chunk = resp.read(4096)
            if not chunk:
                break
            buf += chunk
            while True:
                start = buf.find(b'\xff\xd8')
                end = buf.find(b'\xff\xd9')
                if start < 0 or end < 0 or end < start:
                    # Keep trailing bytes that might start a JPEG.
                    if len(buf) > 2_000_000:
                        buf = buf[-500_000:]
                    break
                frame = buf[start : end + 2]
                buf = buf[end + 2 :]
                frames += 1
                if first_jpeg_len == 0:
                    first_jpeg_len = len(frame)
    elapsed = max(1e-6, time.monotonic() - started)
    return {
        'content_type': content_type,
        'frames': frames,
        'elapsed_s': round(elapsed, 2),
        'approx_fps': round(frames / elapsed, 2),
        'first_jpeg_bytes': first_jpeg_len,
    }


def probe_opencv_device() -> dict:
    try:
        import cv2  # type: ignore
    except ImportError:
        return {'ok': False, 'error': 'opencv not installed'}

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        return {'ok': False, 'error': 'cannot open /dev/video0'}
    ok, frame = cap.read()
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
    cap.release()
    if not ok or frame is None:
        return {
            'ok': False,
            'error': 'opened but no frame',
            'width_px': width,
            'height_px': height,
            'reported_fps': fps,
        }
    h, w = frame.shape[:2]
    return {
        'ok': True,
        'width_px': int(w),
        'height_px': int(h),
        'reported_fps': fps,
        'channels': int(frame.shape[2]) if getattr(frame, 'ndim', 0) == 3 else 1,
    }


def main() -> int:
    print('=== HW-06 USB camera probe ===')
    print('policy: no motor commands')
    print()

    # Confirm motors remain idle while camera is tested.
    try:
        with urllib.request.urlopen(STATUS_URL, timeout=3) as resp:
            status = json.load(resp)
        print(
            'odrive_idle_check',
            {
                'connected': status.get('connected'),
                'v0': status.get('axis0_vel_estimate'),
                'v1': status.get('axis1_vel_estimate'),
            },
        )
    except Exception as exc:  # noqa: BLE001
        print(f'odrive_idle_check skipped: {exc}')

    stream: dict
    try:
        stream = probe_stream()
        print('stream', json.dumps(stream, sort_keys=True))
    except urllib.error.URLError as exc:
        stream = {'ok': False, 'error': str(exc)}
        print('stream FAIL', stream)
    except Exception as exc:  # noqa: BLE001
        stream = {'ok': False, 'error': str(exc)}
        print('stream FAIL', stream)

    device = probe_opencv_device()
    print('opencv_device0', json.dumps(device, sort_keys=True))

    stream_ok = (
        isinstance(stream, dict)
        and stream.get('frames', 0) >= 5
        and 'multipart' in str(stream.get('content_type', '')).lower()
    )
    device_ok = bool(device.get('ok'))
    passed = stream_ok and device_ok
    print(f'PASS={passed}')
    print('NOTE=camera is viewing-only; not used for navigation')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
