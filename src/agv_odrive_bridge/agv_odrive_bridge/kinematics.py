"""Differential-drive kinematics for the physical AGV."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class DiffDriveGeometry:
    """
    Physical wheel geometry.

    Units:
    - wheel_diameter_m: metres
    - wheel_separation_m: metres (left/right contact-center distance)
    """

    wheel_diameter_m: float
    wheel_separation_m: float

    def __post_init__(self) -> None:
        if self.wheel_diameter_m <= 0.0:
            raise ValueError('wheel_diameter_m must be positive')
        if self.wheel_separation_m <= 0.0:
            raise ValueError('wheel_separation_m must be positive')

    @property
    def wheel_radius_m(self) -> float:
        return self.wheel_diameter_m / 2.0

    @property
    def circumference_m(self) -> float:
        return math.pi * self.wheel_diameter_m


@dataclass
class AxisSigns:
    """
    Map physical-forward wheel motion onto ODrive raw turns.

    Confirmed HW-05:
    - axis0/M0 = right wheel; positive raw = forward
    - axis1/M1 = left wheel; negative raw = forward
    """

    right_axis0_forward_sign: float = 1.0
    left_axis1_forward_sign: float = -1.0


def body_to_wheel_mps(
    linear_x_mps: float,
    angular_z_radps: float,
    geometry: DiffDriveGeometry,
) -> tuple[float, float]:
    """Convert body twist to left/right forward wheel speeds (m/s)."""
    left = linear_x_mps - (angular_z_radps * geometry.wheel_separation_m / 2.0)
    right = linear_x_mps + (angular_z_radps * geometry.wheel_separation_m / 2.0)
    return left, right


def wheel_mps_to_turns_per_sec(speed_mps: float, geometry: DiffDriveGeometry) -> float:
    """Convert a forward wheel speed in m/s to turns per second."""
    return speed_mps / geometry.circumference_m


def forward_turns_to_axis_commands(
    left_forward_tps: float,
    right_forward_tps: float,
    signs: AxisSigns,
) -> tuple[float, float]:
    """Convert forward-positive wheel turns/s to raw ODrive axis0/axis1."""
    axis0 = signs.right_axis0_forward_sign * right_forward_tps
    axis1 = signs.left_axis1_forward_sign * left_forward_tps
    return axis0, axis1


def axis_deltas_to_forward_turns(
    axis0_delta_turns: float,
    axis1_delta_turns: float,
    signs: AxisSigns,
) -> tuple[float, float]:
    """Convert raw axis encoder deltas into forward-positive left/right turns."""
    right_forward = signs.right_axis0_forward_sign * axis0_delta_turns
    left_forward = signs.left_axis1_forward_sign * axis1_delta_turns
    return left_forward, right_forward


def integrate_pose(
    x_m: float,
    y_m: float,
    yaw_rad: float,
    left_forward_turns: float,
    right_forward_turns: float,
    geometry: DiffDriveGeometry,
) -> tuple[float, float, float, float, float]:
    """
    Integrate differential-drive pose with the midpoint method.

    Returns x, y, yaw, center distance delta, and yaw delta.
    """
    left_m = left_forward_turns * geometry.circumference_m
    right_m = right_forward_turns * geometry.circumference_m
    ds = 0.5 * (left_m + right_m)
    dyaw = (right_m - left_m) / geometry.wheel_separation_m
    mid_yaw = yaw_rad + 0.5 * dyaw
    x_m = x_m + ds * math.cos(mid_yaw)
    y_m = y_m + ds * math.sin(mid_yaw)
    yaw_rad = math.atan2(math.sin(yaw_rad + dyaw), math.cos(yaw_rad + dyaw))
    return x_m, y_m, yaw_rad, ds, dyaw


def forward_tps_to_drive_api(
    left_forward_tps: float,
    right_forward_tps: float,
) -> tuple[float, float, float]:
    """
    Map forward wheel turns/s into legacy dashboard arcade fields.

    The dashboard mixes:
      axis0 = left_mix * speed
      axis1 = -right_mix * speed
    After HW-05 mapping, that means:
      right_forward_tps = left_mix * speed
      left_forward_tps = right_mix * speed
    """
    speed = max(abs(left_forward_tps), abs(right_forward_tps), 1e-6)
    left_mix = right_forward_tps / speed
    right_mix = left_forward_tps / speed
    linear = 0.5 * (left_mix + right_mix)
    angular = 0.5 * (left_mix - right_mix)
    return linear, angular, speed
