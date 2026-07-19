#!/usr/bin/env python3
"""HW-03: Read-only ESP32 compass serial probe. No motors."""

from __future__ import annotations

import json
import os
import re
import time
from pathlib import Path

try:
    import serial  # type: ignore
except ImportError as exc:  # pragma: no cover
    raise SystemExit(f'pyserial required: {exc}') from exc

BY_ID = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A46089667-if00'
FALLBACK = '/dev/ttyACM1'
BAUD = 115200
DURATION_S = 8.0
HEADING_TEXT_RE = re.compile(
    r'Heading:\s*([0-9]+(?:\.[0-9]+)?)\s*(?:degrees?)?\s*([NSEW]{1,3})?',
    re.IGNORECASE,
)


def resolve_port() -> str:
    if Path(BY_ID).exists() or Path(BY_ID).is_symlink():
        return BY_ID
    if Path(FALLBACK).exists():
        return FALLBACK
    raise SystemExit('FAIL: ESP32 serial port missing')


def parse_line(line: str) -> dict | None:
    line = line.strip()
    if not line:
        return None

    m = HEADING_TEXT_RE.search(line)
    if m:
        return {
            'heading_deg': float(m.group(1)),
            'direction': (m.group(2) or '').upper() or None,
            'source': 'text',
            'raw': line[:160],
        }

    if line.startswith('{'):
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            return None
        if 'heading' in obj or obj.get('type') == 'robot_heading':
            return {
                'heading_deg': float(obj.get('heading', 0.0)),
                'direction': str(obj.get('direction', '')).upper() or None,
                'ok': bool(obj.get('ok', True)),
                'firmware': obj.get('firmware_version'),
                'source': 'json',
                'raw': line[:160],
            }
    return None


def main() -> int:
    port = resolve_port()
    print('=== HW-03 ESP32 compass probe ===')
    print(f'port={port}')
    print(f'baud={BAUD}')
    print(f'duration_s={DURATION_S}')
    print()

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = BAUD
    ser.timeout = 0.5
    ser.dsrdtr = False
    ser.rtscts = False
    ser.open()
    try:
        ser.setDTR(False)
        ser.setRTS(False)
    except Exception:
        pass

    t0 = time.monotonic()
    lines = 0
    headings = 0
    last = None
    samples: list[dict] = []
    while time.monotonic() - t0 < DURATION_S:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('utf-8', errors='ignore')
        lines += 1
        parsed = parse_line(line)
        if parsed is None:
            continue
        headings += 1
        last = parsed
        if len(samples) < 5:
            samples.append(parsed)

    ser.close()
    elapsed = time.monotonic() - t0
    print(f'lines_read={lines}')
    print(f'heading_messages={headings}')
    print(f'elapsed_s={elapsed:.2f}')
    if last:
        print(f'last_heading_deg={last.get("heading_deg")}')
        print(f'last_direction={last.get("direction")}')
        print(f'last_source={last.get("source")}')
        print(f'last_raw={last.get("raw")}')
    print('samples:')
    for item in samples:
        print(' ', item)

    ok = headings >= 3 and last is not None and isinstance(last.get('heading_deg'), float)
    print(f'PASS={ok}')
    print('NOTE=compass is display-only; not used for odometry/SLAM/Nav2')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
