#!/usr/bin/env python3
"""HW-03: Poll live compass telemetry without opening the serial port."""

from __future__ import annotations

import json
import time
import urllib.request

URL = 'http://127.0.0.1:8081/api/compass'
SAMPLES = 10
INTERVAL_S = 0.5


def fetch() -> dict:
    with urllib.request.urlopen(URL, timeout=3) as resp:
        return json.load(resp)


def main() -> int:
    print('=== HW-03 ESP32 compass API freshness ===')
    print(f'url={URL}')
    print()

    rows = []
    for i in range(SAMPLES):
        data = fetch()
        rows.append(data)
        print(
            f"[{i}] heading={data.get('heading')} "
            f"dir={data.get('direction')} "
            f"ok={data.get('ok')} active={data.get('active')} "
            f"age_sec={data.get('age_sec')} port={data.get('port')} "
            f"fw={data.get('firmware')}"
        )
        time.sleep(INTERVAL_S)

    headings = [float(r['heading']) for r in rows if r.get('heading') is not None]
    ages = [float(r['age_sec']) for r in rows if r.get('age_sec') is not None]
    ports = {r.get('port') for r in rows}
    ok_all = all(bool(r.get('ok')) and bool(r.get('active')) for r in rows)
    fresh = all(a is not None and a < 1.5 for a in ages)
    port_ok = any(
        p and 'usb-1a86_USB_Single_Serial_5A46089667-if00' in str(p) for p in ports
    )

    print()
    print(f'samples={len(rows)}')
    print(f'heading_min={min(headings) if headings else None}')
    print(f'heading_max={max(headings) if headings else None}')
    print(f'age_max_sec={max(ages) if ages else None}')
    print(f'ports={ports}')
    print(f'firmware={rows[-1].get("firmware")}')
    print(f'last_line={rows[-1].get("last_line")}')

    passed = ok_all and fresh and port_ok and len(headings) == SAMPLES
    print(f'PASS={passed}')
    print('NOTE=compass remains display-only')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
