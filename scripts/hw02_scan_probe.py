#!/usr/bin/env python3
"""HW-02: short read-only /scan listener. No motors."""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanProbe(Node):
    def __init__(self) -> None:
        super().__init__('hw02_scan_probe')
        self.count = 0
        self.last: LaserScan | None = None
        self.t0 = time.monotonic()
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self.count += 1
        self.last = msg


def main() -> int:
    rclpy.init()
    node = ScanProbe()
    end = time.monotonic() + 6.0
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    elapsed = max(1e-6, time.monotonic() - node.t0)
    msg = node.last
    if msg is None:
        print('FAIL: no LaserScan received in 6s')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    beams = len(msg.ranges)
    valid = sum(
        1
        for v in msg.ranges
        if math.isfinite(v) and msg.range_min <= v <= msg.range_max
    )
    rate = node.count / elapsed
    print('frame_id=', msg.header.frame_id)
    print('beam_count=', beams)
    print('valid_in_range=', valid)
    print(f'range_min_m={msg.range_min}')
    print(f'range_max_m={msg.range_max}')
    print(f'angle_min_rad={msg.angle_min}')
    print(f'angle_max_rad={msg.angle_max}')
    print(f'samples={node.count}')
    print(f'elapsed_s={elapsed:.2f}')
    print(f'rate_hz={rate:.2f}')
    ok = (
        msg.header.frame_id == 'laser_frame'
        and beams > 0
        and rate >= 4.0
        and msg.range_min < msg.range_max
    )
    print('PASS=', ok)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
