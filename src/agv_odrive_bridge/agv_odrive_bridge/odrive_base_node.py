"""
Linorobot2-compatible ODrive base bridge for the physical AGV.

Replaces micro-ROS firmware:
- Publishes /odom and odom→base_footprint TF from ODrive encoders
- Subscribes to /cmd_vel and commands ODrive through the existing dashboard HTTP API

Confirmed HW-05 mapping:
- axis0/M0 = right wheel; positive = forward
- axis1/M1 = left wheel; negative = forward
"""

from __future__ import annotations

import json
import math
import time
from typing import Any
import urllib.error
import urllib.request

from agv_odrive_bridge.kinematics import (
    axis_deltas_to_forward_turns,
    AxisSigns,
    body_to_wheel_mps,
    DiffDriveGeometry,
    forward_tps_to_drive_api,
    integrate_pose,
    wheel_mps_to_turns_per_sec,
)
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert yaw (rad) to a geometry_msgs quaternion."""
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def _as_bool(value: Any) -> bool:
    """Parse launch/YAML boolean values safely (string 'false' must stay false)."""
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ('1', 'true', 'yes', 'on')
    return bool(value)


class DashboardClient:
    """Minimal HTTP client for the existing Pi dashboard motor owner."""

    def __init__(self, base_url: str, timeout_s: float) -> None:
        self._base = base_url.rstrip('/')
        self._timeout_s = timeout_s

    def get_json(self, path: str) -> dict[str, Any]:
        with urllib.request.urlopen(self._base + path, timeout=self._timeout_s) as resp:
            payload = json.load(resp)
        if not isinstance(payload, dict):
            raise ValueError(f'{path} did not return a JSON object')
        return payload

    def post_json(self, path: str, body: dict[str, Any]) -> dict[str, Any]:
        data = json.dumps(body).encode('utf-8')
        req = urllib.request.Request(
            self._base + path,
            data=data,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urllib.request.urlopen(req, timeout=self._timeout_s) as resp:
            payload = json.load(resp)
        if not isinstance(payload, dict):
            raise ValueError(f'{path} did not return a JSON object')
        return payload


class OdriveBaseNode(Node):
    """Wheel odometry publisher and /cmd_vel consumer for linorobot2."""

    def __init__(self) -> None:
        super().__init__('agv_odrive_base')

        self.declare_parameter('dashboard_url', 'http://127.0.0.1:8081')
        self.declare_parameter('http_timeout_s', 0.35)
        self.declare_parameter('wheel_diameter_m', 0.1778)
        self.declare_parameter('wheel_separation_m', 0.3302)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('rate_hz', 30.0)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('max_linear_mps', 0.20)
        self.declare_parameter('max_angular_radps', 0.4)
        self.declare_parameter('max_wheel_turns_per_sec', 0.6)
        self.declare_parameter('max_encoder_delta_turns', 2.0)
        # Hoverboard motors often need ~0.28–0.35 turns/s before they overcome stiction.
        self.declare_parameter('min_drive_turns_per_sec', 0.30)
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('publish_tf', True)

        self._geometry = DiffDriveGeometry(
            float(self.get_parameter('wheel_diameter_m').value),
            float(self.get_parameter('wheel_separation_m').value),
        )
        self._signs = AxisSigns()
        self._client = DashboardClient(
            str(self.get_parameter('dashboard_url').value),
            float(self.get_parameter('http_timeout_s').value),
        )
        self._enable_motion = _as_bool(self.get_parameter('enable_motion').value)
        self._cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)
        self._max_linear = float(self.get_parameter('max_linear_mps').value)
        self._max_angular = float(self.get_parameter('max_angular_radps').value)
        self._max_wheel_tps = float(self.get_parameter('max_wheel_turns_per_sec').value)
        self._min_drive_tps = float(self.get_parameter('min_drive_turns_per_sec').value)
        self._max_delta = float(self.get_parameter('max_encoder_delta_turns').value)
        self._publish_tf = bool(self.get_parameter('publish_tf').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._prev_a0: float | None = None
        self._prev_a1: float | None = None
        self._prev_mono: float | None = None
        self._last_cmd_mono: float | None = None
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self._rejected = 0
        self._stopped_for_timeout = False
        self._encoders_ok = False
        self._last_encoder_warn_mono = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._odom_pub = self.create_publisher(
            Odometry, str(self.get_parameter('odom_topic').value), qos
        )
        self._tf = TransformBroadcaster(self)
        self.create_subscription(
            Twist,
            str(self.get_parameter('cmd_vel_topic').value),
            self._on_cmd_vel,
            10,
        )

        period = 1.0 / max(1.0, float(self.get_parameter('rate_hz').value))
        self.create_timer(period, self._on_timer)

        self._force_stop('startup zero command')
        self.get_logger().info(
            'AGV ODrive bridge ready: '
            f'motion_enabled={self._enable_motion}, '
            f'd={self._geometry.wheel_diameter_m:.4f} m, '
            f'track={self._geometry.wheel_separation_m:.4f} m, '
            f'M0=right(+fwd) M1=left(-fwd)'
        )
        if not self._enable_motion:
            self.get_logger().warn(
                'enable_motion:=false — odometry only; /cmd_vel will not move motors'
            )

    def _force_stop(self, reason: str) -> None:
        """Zero motors via soft /api/drive; fall back to /api/stop if needed."""
        try:
            self._client.post_json(
                '/api/drive',
                {'linear': 0.0, 'angular': 0.0, 'speed': 0.0},
            )
            self.get_logger().info(reason, throttle_duration_sec=2.0)
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as exc:
            try:
                self._client.post_json('/api/stop', {})
            except (urllib.error.URLError, TimeoutError, ValueError, OSError):
                pass
            self.get_logger().error(f'failed to stop motors: {exc}')

    def _on_cmd_vel(self, msg: Twist) -> None:
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.get_logger().error('rejecting non-finite /cmd_vel')
            self._cmd_linear = 0.0
            self._cmd_angular = 0.0
            self._force_stop('non-finite cmd_vel')
            return
        self._cmd_linear = max(-self._max_linear, min(self._max_linear, linear))
        self._cmd_angular = max(-self._max_angular, min(self._max_angular, angular))
        self._last_cmd_mono = time.monotonic()
        self._stopped_for_timeout = False
        self.get_logger().info(
            f'cmd_vel accepted linear={self._cmd_linear:.3f} angular={self._cmd_angular:.3f}',
            throttle_duration_sec=1.0,
        )

    def _apply_cmd(self) -> None:
        if not self._enable_motion:
            return
        now = time.monotonic()
        if self._last_cmd_mono is None or (now - self._last_cmd_mono) > self._cmd_timeout_s:
            if not self._stopped_for_timeout:
                self._force_stop('cmd_vel timeout — motors zeroed')
                self._stopped_for_timeout = True
            self._cmd_linear = 0.0
            self._cmd_angular = 0.0
            return

        left_mps, right_mps = body_to_wheel_mps(
            self._cmd_linear, self._cmd_angular, self._geometry
        )
        left_tps = wheel_mps_to_turns_per_sec(left_mps, self._geometry)
        right_tps = wheel_mps_to_turns_per_sec(right_mps, self._geometry)
        left_tps = max(-self._max_wheel_tps, min(self._max_wheel_tps, left_tps))
        right_tps = max(-self._max_wheel_tps, min(self._max_wheel_tps, right_tps))
        linear, angular, speed = forward_tps_to_drive_api(left_tps, right_tps)
        # Small joystick deflections map to tiny turn rates that can't overcome
        # hoverboard stiction — boost to a usable minimum while holding the mix.
        if (
            (abs(self._cmd_linear) > 0.01 or abs(self._cmd_angular) > 0.01)
            and speed < self._min_drive_tps
        ):
            speed = min(self._max_wheel_tps, self._min_drive_tps)
        try:
            result = self._client.post_json(
                '/api/drive',
                {'linear': linear, 'angular': angular, 'speed': speed},
            )
            msg = str(result.get('message') or '')
            if msg.startswith('Safety:') or 'blocked' in msg.lower():
                self.get_logger().warning(msg, throttle_duration_sec=1.0)
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as exc:
            self.get_logger().error(
                f'drive command failed: {exc}',
                throttle_duration_sec=1.0,
            )

    def _warn_encoders(self, detail: str) -> None:
        """Throttle encoder-loss warnings so a dead ODrive cannot flood the journal."""
        now = time.monotonic()
        if now - self._last_encoder_warn_mono < 5.0:
            return
        self._last_encoder_warn_mono = now
        was_ok = self._encoders_ok
        self._encoders_ok = False
        if was_ok:
            self.get_logger().error(
                f'ODrive encoders lost ({detail}) — holding last pose so /odom TF stays alive'
            )
        else:
            self.get_logger().warning(
                f'ODrive encoders unavailable ({detail}) — publishing stationary /odom'
            )

    def _on_timer(self) -> None:
        self._apply_cmd()
        try:
            enc = self._client.get_json('/api/encoders')
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as exc:
            self._warn_encoders(str(exc))
            # Keep odom→base_footprint alive so SLAM/Nav2 can still process /scan.
            self._publish_odom(0.0, 0.0)
            return

        if not enc.get('ok', False):
            self._warn_encoders(str(enc.get('error', 'not ok')))
            self._publish_odom(0.0, 0.0)
            return

        try:
            a0 = float(enc['a0'])
            a1 = float(enc['a1'])
        except (KeyError, TypeError, ValueError) as exc:
            self._warn_encoders(f'invalid payload: {exc}')
            self._publish_odom(0.0, 0.0)
            return

        now = time.monotonic()
        if not self._encoders_ok:
            self.get_logger().info('ODrive encoders restored')
            self._encoders_ok = True
            # Resync baselines after a disconnect so the first delta is not a jump.
            self._prev_a0 = a0
            self._prev_a1 = a1
            self._prev_mono = now
            self._publish_odom(0.0, 0.0)
            return

        if self._prev_a0 is None or self._prev_a1 is None or self._prev_mono is None:
            self._prev_a0 = a0
            self._prev_a1 = a1
            self._prev_mono = now
            self._publish_odom(0.0, 0.0)
            return

        dt = now - self._prev_mono
        if dt <= 0.0:
            return

        da0 = a0 - self._prev_a0
        da1 = a1 - self._prev_a1
        self._prev_a0 = a0
        self._prev_a1 = a1
        self._prev_mono = now

        if abs(da0) > self._max_delta or abs(da1) > self._max_delta:
            self._rejected += 1
            self.get_logger().warning(
                f'rejected encoder jump da0={da0:.3f} da1={da1:.3f}; '
                f'rejected_count={self._rejected}'
            )
            self._publish_odom(0.0, 0.0)
            return

        left_fwd, right_fwd = axis_deltas_to_forward_turns(da0, da1, self._signs)
        self._x, self._y, self._yaw, ds, dyaw = integrate_pose(
            self._x, self._y, self._yaw, left_fwd, right_fwd, self._geometry
        )
        self._publish_odom(ds / dt, dyaw / dt)

    def _publish_odom(self, vx: float, wz: float) -> None:
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = yaw_to_quaternion(self._yaw)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self._odom_pub.publish(odom)

        if self._publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = self._x
            tf.transform.translation.y = self._y
            tf.transform.rotation = yaw_to_quaternion(self._yaw)
            self._tf.sendTransform(tf)

    def destroy_node(self) -> bool:
        self._force_stop('shutdown zero command')
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    """Run the ODrive base bridge node."""
    rclpy.init(args=args)
    node = OdriveBaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
