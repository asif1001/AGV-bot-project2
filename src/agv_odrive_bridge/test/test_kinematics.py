"""Unit tests for AGV differential-drive kinematics."""

from agv_odrive_bridge.kinematics import (
    axis_deltas_to_forward_turns,
    AxisSigns,
    body_to_wheel_mps,
    DiffDriveGeometry,
    forward_tps_to_drive_api,
    forward_turns_to_axis_commands,
    integrate_pose,
)


def test_forward_command_signs() -> None:
    signs = AxisSigns()
    axis0, axis1 = forward_turns_to_axis_commands(0.2, 0.2, signs)
    assert axis0 == 0.2
    assert axis1 == -0.2


def test_encoder_deltas_to_forward() -> None:
    signs = AxisSigns()
    left, right = axis_deltas_to_forward_turns(0.1, -0.1, signs)
    assert abs(left - 0.1) < 1e-9
    assert abs(right - 0.1) < 1e-9


def test_drive_api_forward_mapping() -> None:
    linear, angular, speed = forward_tps_to_drive_api(0.2, 0.2)
    assert abs(speed - 0.2) < 1e-9
    assert abs(linear - 1.0) < 1e-9
    assert abs(angular) < 1e-9


def test_pure_rotation_wheels_opposite() -> None:
    geometry = DiffDriveGeometry(0.1778, 0.3302)
    left, right = body_to_wheel_mps(0.0, 1.0, geometry)
    assert left < 0.0
    assert right > 0.0
    assert abs(abs(left) - abs(right)) < 1e-9


def test_forward_integration_increases_x() -> None:
    geometry = DiffDriveGeometry(0.1778, 0.3302)
    x, y, yaw, ds, dyaw = integrate_pose(0.0, 0.0, 0.0, 0.1, 0.1, geometry)
    assert x > 0.0
    assert abs(y) < 1e-9
    assert abs(yaw) < 1e-9
    assert ds > 0.0
    assert abs(dyaw) < 1e-9
