#!/usr/bin/env python3
"""HW-04: ODrive telemetry + force zero velocity. No motion commands."""

from __future__ import annotations

import json
import time
import urllib.error
import urllib.request

BASE = 'http://127.0.0.1:8081'


def get_json(path: str) -> dict:
    with urllib.request.urlopen(BASE + path, timeout=4) as resp:
        return json.load(resp)


def post_json(path: str, payload: dict) -> dict:
    data = json.dumps(payload).encode('utf-8')
    req = urllib.request.Request(
        BASE + path,
        data=data,
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    with urllib.request.urlopen(req, timeout=4) as resp:
        return json.load(resp)


def main() -> int:
    print('=== HW-04 ODrive telemetry (zero-only) ===')
    print('policy: do not command nonzero wheel velocity')
    print()

    # Prefer stop/zero endpoints before reading.
    for path, payload in (
        ('/api/stop', {}),
        ('/api/drive', {'linear': 0.0, 'angular': 0.0}),
    ):
        try:
            out = post_json(path, payload)
            print(f'zero via {path}: {out}')
        except urllib.error.HTTPError as exc:
            body = exc.read().decode('utf-8', errors='replace')
            print(f'zero via {path}: HTTP {exc.code} {body[:200]}')
        except Exception as exc:  # noqa: BLE001
            print(f'zero via {path}: {exc}')

    time.sleep(0.3)

    status = get_json('/api/status')
    enc = get_json('/api/encoders')

    print()
    print('--- status ---')
    keys = [
        'connected',
        'odrive_serial',
        'bus_voltage',
        'battery_percent',
        'axis0_state',
        'axis1_state',
        'axis0_vel_estimate',
        'axis1_vel_estimate',
        'axis0_pos',
        'axis1_pos',
        'encoder0_ready',
        'encoder1_ready',
        'motor0_calibrated',
        'motor1_calibrated',
        'estop',
        'message',
    ]
    for key in keys:
        if key in status:
            print(f'{key}={status.get(key)}')

    print()
    print('--- encoders ---')
    print(json.dumps(enc, indent=2, sort_keys=True))

    # Second sample to prove positions/velocities update or stay finite.
    time.sleep(0.5)
    enc2 = get_json('/api/encoders')
    print()
    print('--- encoders +0.5s ---')
    print(json.dumps(enc2, indent=2, sort_keys=True))

    connected = bool(status.get('connected'))
    serial = str(status.get('odrive_serial') or '')
    bus = status.get('bus_voltage')
    enc_ok = bool(enc.get('ok')) and bool(enc2.get('ok'))
    finite_pos = all(
        isinstance(enc2.get(k), (int, float)) for k in ('a0', 'a1', 'v0', 'v1')
    )
    encoders_ready = (
        status.get('encoder0_ready') is True and status.get('encoder1_ready') is True
    )
    # Velocities should be near zero after stop.
    v0 = abs(float(status.get('axis0_vel_estimate') or enc2.get('v0') or 0.0))
    v1 = abs(float(status.get('axis1_vel_estimate') or enc2.get('v1') or 0.0))
    near_zero = v0 < 0.05 and v1 < 0.05

    print()
    print(f'connected={connected}')
    print(f'serial={serial}')
    print(f'bus_voltage_v={bus}')
    print(f'encoders_ok={enc_ok}')
    print(f'encoders_ready={encoders_ready}')
    print(f'vel_near_zero={near_zero} (v0={v0}, v1={v1})')

    passed = (
        connected
        and bool(serial)
        and bus is not None
        and float(bus) > 20.0
        and enc_ok
        and finite_pos
        and encoders_ready
        and near_zero
    )
    print(f'PASS={passed}')
    print('NOTE=no nonzero motion commanded; wheel-direction test is HW-05')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
