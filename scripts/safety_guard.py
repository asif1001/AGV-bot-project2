#!/usr/bin/env python3
"""LiDAR safety envelope — block motion toward obstacles, allow escape the other way."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

# Default clearance (m) — overridden at runtime via SettingsStore.
SAFETY_CLEARANCE_M = 0.18
SAFETY_SLOW_MARGIN_M = 0.18
LIDAR_STALE_S = 1.5
MIN_LIDAR_RANGE_M = 0.10
MOTION_VEL_THRESH = 0.06
DRIVE_DEADZONE = 0.05
# Hysteresis so flickering lidar near the limit doesn't stutter drive.
CLEAR_HYSTERESIS_M = 0.04


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def sector_clearance(
    points: List[Dict[str, float]],
    a_lo: float,
    a_hi: float,
) -> float:
    """Nearest LiDAR range in [a_lo, a_hi] radians (robot frame, 0 = forward)."""
    if not points:
        return 99.0
    nearest = 99.0
    for p in points:
        a = float(p.get('a', 0.0))
        r = float(p.get('r', 99.0))
        if not math.isfinite(r) or r < MIN_LIDAR_RANGE_M:
            continue
        if a_lo <= a <= a_hi:
            nearest = min(nearest, r)
    return nearest


def clearance_map(points: List[Dict[str, float]]) -> Dict[str, float]:
    """Clearance by direction plus overall minimum."""
    front = sector_clearance(points, -math.radians(40), math.radians(40))
    rear = sector_clearance(points, math.radians(140), math.radians(220))
    left = sector_clearance(points, math.radians(30), math.radians(100))
    right = sector_clearance(points, -math.radians(100), -math.radians(30))
    front_left = sector_clearance(points, math.radians(8), math.radians(80))
    front_right = sector_clearance(points, -math.radians(80), -math.radians(8))
    mins = [front, rear, left, right, front_left, front_right]
    return {
        'front': front,
        'rear': rear,
        'left': left,
        'right': right,
        'front_left': front_left,
        'front_right': front_right,
        'min_all': min(mins),
    }


class SafetyGuard:
    """Clamp drive commands and run a background watchdog."""

    def __init__(
        self,
        *,
        get_lidar: Callable[[], Dict[str, Any]],
        get_motion: Callable[[], Dict[str, Any]],
        stop_drive: Callable[[], None],
        get_clearances: Optional[Callable[[], Dict[str, float]]] = None,
        hz: float = 15.0,
    ) -> None:
        self._get_lidar = get_lidar
        self._get_motion = get_motion
        self._stop_drive = stop_drive
        self._get_clearances = get_clearances
        self._hz = float(hz)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._last_message = 'Safety clearance active.'
        self._last_sectors: Dict[str, float] = {}
        self._last_block = ''
        self._trip_count = 0
        # Per-sector latch: once blocked, stay blocked until clearance + hysteresis.
        self._latched: Dict[str, bool] = {
            'front': False, 'rear': False, 'left': False, 'right': False,
        }

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._watchdog, name='SafetyGuard', daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _lidar_points(self) -> Tuple[List[Dict[str, float]], float]:
        lidar = self._get_lidar() or {}
        age = float(lidar.get('age_sec') or 99.0)
        pts = lidar.get('points') or []
        return pts, age

    def sectors(self) -> Dict[str, float]:
        pts, age = self._lidar_points()
        if not pts or age > LIDAR_STALE_S:
            return {}
        sec = clearance_map(pts)
        with self._lock:
            self._last_sectors = sec
        return sec

    def is_moving(self) -> bool:
        motion = self._get_motion() or {}
        if not motion.get('ok'):
            return False
        v0 = abs(float(motion.get('v0') or 0.0))
        v1 = abs(float(motion.get('v1') or 0.0))
        return (v0 + v1) > MOTION_VEL_THRESH

    def _limits(self) -> Dict[str, float]:
        if self._get_clearances is not None:
            try:
                c = self._get_clearances() or {}
                if c:
                    return {
                        'front': float(c.get('front', SAFETY_CLEARANCE_M)),
                        'rear': float(c.get('rear', SAFETY_CLEARANCE_M)),
                        'left': float(c.get('left', SAFETY_CLEARANCE_M)),
                        'right': float(c.get('right', SAFETY_CLEARANCE_M)),
                    }
            except Exception:
                pass
        return {
            'front': SAFETY_CLEARANCE_M,
            'rear': SAFETY_CLEARANCE_M,
            'left': SAFETY_CLEARANCE_M,
            'right': SAFETY_CLEARANCE_M,
        }

    def clamp_drive(
        self,
        linear: float,
        angular: float,
        speed: float,
    ) -> Tuple[float, float, float, str]:
        """
        Block motion toward a close obstacle; allow escape the other way.

        Example: obstacle 18 cm ahead blocks forward, but reverse still works
        as long as the rear sector is clear.
        """
        linear = _clamp(float(linear), -1.0, 1.0)
        angular = _clamp(float(angular), -1.0, 1.0)
        speed = max(0.0, min(2.0, float(speed)))

        if abs(linear) < DRIVE_DEADZONE and abs(angular) < DRIVE_DEADZONE:
            return linear, angular, speed, ''

        sec = self.sectors()
        if not sec:
            return linear, angular, speed, ''

        lim = self._limits()
        block = ''
        out_l = linear
        out_a = angular

        def _blocked(sector: str, distance: float, limit: float) -> bool:
            """True while inside limit, or while latched until hysteresis clears."""
            if distance < limit:
                self._latched[sector] = True
                return True
            if self._latched.get(sector) and distance < (limit + CLEAR_HYSTERESIS_M):
                return True
            self._latched[sector] = False
            return False

        # Forward: nearest front-ish return must stay outside front clearance.
        if linear > DRIVE_DEADZONE:
            need = min(sec['front'], sec['front_left'], sec['front_right'])
            if angular > DRIVE_DEADZONE:
                need = min(need, sec['left'])
            elif angular < -DRIVE_DEADZONE:
                need = min(need, sec['right'])
            min_f = lim['front']
            if _blocked('front', need, min_f):
                out_l = 0.0
                block = (
                    f'Safety: obstacle {need * 100:.0f} cm ahead '
                    f'(min {min_f * 100:.0f} cm) — reverse OK'
                )

        # Reverse: only blocked by rear obstacles (front obstacle must NOT stop reverse).
        if linear < -DRIVE_DEADZONE and _blocked('rear', sec['rear'], lim['rear']):
            out_l = 0.0
            block = (
                f'Safety: obstacle {sec["rear"] * 100:.0f} cm behind '
                f'(min {lim["rear"] * 100:.0f} cm)'
            )

        if angular > DRIVE_DEADZONE and _blocked('left', sec['left'], lim['left']):
            out_a = 0.0
            if not block:
                block = (
                    f'Safety: obstacle {sec["left"] * 100:.0f} cm on left '
                    f'(min {lim["left"] * 100:.0f} cm)'
                )

        if angular < -DRIVE_DEADZONE and _blocked('right', sec['right'], lim['right']):
            out_a = 0.0
            if not block:
                block = (
                    f'Safety: obstacle {sec["right"] * 100:.0f} cm on right '
                    f'(min {lim["right"] * 100:.0f} cm)'
                )

        # Do NOT blanket-stop on min_all — that incorrectly blocked reverse when
        # only the front sector was close.

        with self._lock:
            self._last_block = block
            if block:
                self._last_message = block
            else:
                self._last_message = (
                    f'Safety OK · nearest {sec["min_all"] * 100:.0f} cm'
                )

        return out_l, out_a, speed, block

    def _watchdog(self) -> None:
        """Emergency stop only when moving into a violated sector."""
        period = 1.0 / max(4.0, self._hz)
        while not self._stop.is_set():
            try:
                sec = self.sectors()
                lim = self._limits()
                if not sec or not self.is_moving():
                    time.sleep(period)
                    continue
                motion = self._get_motion() or {}
                v0 = float(motion.get('v0') or 0.0)
                v1 = float(motion.get('v1') or 0.0)
                # HW mapping: forward ≈ axis0 +, axis1 −
                forward_proxy = 0.5 * (v0 - v1)
                trip = False
                msg = ''
                if forward_proxy > MOTION_VEL_THRESH:
                    need = min(
                        sec['front'], sec['front_left'], sec['front_right']
                    )
                    if need < lim['front']:
                        trip = True
                        msg = (
                            f'Safety STOP: obstacle {need * 100:.0f} cm ahead '
                            f'(min {lim["front"] * 100:.0f} cm)'
                        )
                elif forward_proxy < -MOTION_VEL_THRESH:
                    if sec['rear'] < lim['rear']:
                        trip = True
                        msg = (
                            f'Safety STOP: obstacle {sec["rear"] * 100:.0f} cm behind '
                            f'(min {lim["rear"] * 100:.0f} cm)'
                        )
                if trip:
                    self._stop_drive()
                    with self._lock:
                        self._trip_count += 1
                        self._last_message = msg
                        self._last_block = msg
            except Exception:
                pass
            time.sleep(period)

    def status(self) -> Dict[str, Any]:
        with self._lock:
            sec = dict(self._last_sectors)
            msg = self._last_message
            blocked = bool(self._last_block)
            trips = self._trip_count
        lim = self._limits()
        return {
            'clearance_m': min(lim.values()),
            'clearances_cm': {k: round(v * 100.0, 1) for k, v in lim.items()},
            'active': True,
            'message': msg,
            'blocked': blocked,
            'trip_count': trips,
            'sectors_cm': {
                k: round(v * 100.0, 1) for k, v in sec.items()
            } if sec else {},
            'min_cm': round(sec.get('min_all', 99.0) * 100.0, 1) if sec else None,
        }
