"""Serve a dead-man joystick UI that publishes low-speed mapping commands."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
from threading import Lock, Thread
import time
from typing import Any
from urllib import error, request
import zlib

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (
    PoseStamped,
    PoseWithCovarianceStamped,
    Twist,
)
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    """Return (x, y, z, w) quaternion for a yaw about Z."""
    half = 0.5 * float(yaw)
    return 0.0, 0.0, math.sin(half), math.cos(half)


def _png_chunk(tag: bytes, data: bytes) -> bytes:
    """Encode one PNG chunk."""
    return (
        struct.pack('>I', len(data))
        + tag
        + data
        + struct.pack('>I', zlib.crc32(tag + data) & 0xFFFFFFFF)
    )


def encode_gray_png(width: int, height: int, pixels: bytes) -> bytes:
    """Encode an 8-bit grayscale image as a PNG byte string."""
    if width <= 0 or height <= 0:
        raise ValueError('invalid image size')
    if len(pixels) != width * height:
        raise ValueError('pixel buffer size mismatch')
    raw = b''.join(
        b'\x00' + pixels[row * width:(row + 1) * width]
        for row in range(height)
    )
    return (
        b'\x89PNG\r\n\x1a\n'
        + _png_chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0))
        + _png_chunk(b'IDAT', zlib.compress(raw, 6))
        + _png_chunk(b'IEND', b'')
    )


def validate_map_name(name: str) -> str:
    """Reject path traversal and require a simple map stem."""
    cleaned = str(name).strip()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', cleaned):
        raise ValueError(
            'name must use 1-64 letters, numbers, hyphens, or underscores'
        )
    return cleaned


def parse_map_yaml(path: Path) -> dict[str, Any]:
    """Parse the small subset of map YAML written by map_saver."""
    values: dict[str, Any] = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith('#') or ':' not in stripped:
            continue
        key, raw = stripped.split(':', 1)
        key = key.strip()
        raw = raw.strip()
        if key == 'origin':
            inner = raw.strip('[]')
            parts = [float(part.strip()) for part in inner.split(',')]
            if len(parts) < 2:
                raise ValueError(f'invalid origin in {path.name}')
            values['origin'] = parts
        elif key == 'resolution':
            values['resolution'] = float(raw)
        elif key == 'image':
            values['image'] = raw.strip('"\'')
        elif key == 'negate':
            values['negate'] = int(raw)
    if 'resolution' not in values or 'origin' not in values:
        raise ValueError(f'incomplete map metadata in {path.name}')
    if 'image' not in values:
        values['image'] = path.with_suffix('.pgm').name
    values.setdefault('negate', 0)
    return values


def read_pgm(path: Path) -> tuple[int, int, bytes]:
    """Read a binary P5 PGM into width, height, and grayscale pixels."""
    with path.open('rb') as handle:
        magic = handle.readline().strip()
        if magic != b'P5':
            raise ValueError(f'{path.name} is not a binary P5 PGM')
        while True:
            line = handle.readline()
            if not line:
                raise ValueError(f'{path.name} is truncated')
            if line.startswith(b'#'):
                continue
            width_s, height_s = line.split()
            break
        maxval = int(handle.readline().strip())
        width = int(width_s)
        height = int(height_s)
        if maxval != 255:
            raise ValueError(f'{path.name} maxval must be 255')
        pixels = handle.read(width * height)
        if len(pixels) != width * height:
            raise ValueError(f'{path.name} pixel data is incomplete')
        return width, height, pixels


class MappingWebServer(Node):
    """Publish bounded joystick commands and stop when browser input expires."""

    def __init__(self) -> None:
        super().__init__('mapping_web_server')
        self.declare_parameter('http_port', 8090)
        self.declare_parameter('max_linear_mps', 0.10)
        self.declare_parameter('max_angular_rps', 0.12)
        self.declare_parameter('command_timeout_s', 0.35)
        self.declare_parameter(
            'dashboard_stop_url',
            'http://127.0.0.1:8081/api/stop',
        )
        self.declare_parameter(
            'camera_stream_url',
            'http://127.0.0.1:8080/stream',
        )
        self.declare_parameter('map_max_side_px', 640)
        self.declare_parameter('map_save_directory', '/home/rpi4/rpi4_ws/maps')

        self._max_linear = float(
            self.get_parameter('max_linear_mps').value
        )
        self._max_angular = float(
            self.get_parameter('max_angular_rps').value
        )
        self._timeout = float(
            self.get_parameter('command_timeout_s').value
        )
        self._dashboard_stop_url = str(
            self.get_parameter('dashboard_stop_url').value
        )
        self._camera_stream_url = str(
            self.get_parameter('camera_stream_url').value
        )
        self._map_max_side = int(
            self.get_parameter('map_max_side_px').value
        )
        self._map_save_directory = Path(
            str(self.get_parameter('map_save_directory').value)
        )
        self._publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self._last_command_at = 0.0
        self._active = False
        self._stopped_for_timeout = True
        self._map_lock = Lock()
        self._save_lock = Lock()
        self._latest_map: OccupancyGrid | None = None
        self._map_png = b''
        self._map_meta: dict[str, Any] = {
            'available': False,
            'width': 0,
            'height': 0,
            'resolution': 0.0,
            'known_cells': 0,
            'occupied_cells': 0,
            'age_s': None,
        }
        self._map_received_at = 0.0

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Autonomous navigation (AMCL + Nav2) control.
        self._initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10
        )
        self._nav_action = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses'
        )
        self._nav_lock = Lock()
        self._nav_proc: subprocess.Popen | None = None
        self._nav_map: str | None = None
        self._nav_goal_handle = None
        self._nav_state: dict[str, Any] = {
            'stack_running': False,
            'mission_active': False,
            'last_result': None,
            'current_waypoint': None,
            'total_waypoints': 0,
            'distance_remaining_m': None,
            'message': 'idle',
        }

        share = Path(get_package_share_directory('agv_odrive_bridge'))
        self._html = (share / 'web' / 'mapping_control.html').read_bytes()

        port = int(self.get_parameter('http_port').value)
        handler = self._make_handler()
        self._httpd = ThreadingHTTPServer(('0.0.0.0', port), handler)
        self._http_thread = Thread(
            target=self._httpd.serve_forever,
            name='mapping-web-http',
            daemon=True,
        )
        self._http_thread.start()
        self.create_timer(0.05, self._watchdog)
        self.create_timer(1.0, self._refresh_map_png)
        self.get_logger().info(
            f'Mapping controller ready on port {port}; '
            f'limits={self._max_linear:.2f} m/s, '
            f'{self._max_angular:.2f} rad/s'
        )

    def _on_map(self, message: OccupancyGrid) -> None:
        """Store the latest occupancy grid for web rendering."""
        with self._map_lock:
            self._latest_map = message
            self._map_received_at = time.monotonic()

    def _robot_pixel(
        self,
        message: OccupancyGrid,
        width: int,
        height: int,
        scale: float,
    ) -> tuple[int, int, float] | None:
        """Project the robot pose into the rendered map image."""
        try:
            transform = self._tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                rclpy.time.Time(),
            )
        except TransformException:
            try:
                transform = self._tf_buffer.lookup_transform(
                    'map',
                    'base_link',
                    rclpy.time.Time(),
                )
            except TransformException:
                return None
        x = transform.transform.translation.x
        y = transform.transform.translation.y
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        origin = message.info.origin.position
        resolution = message.info.resolution
        col = int((x - origin.x) / resolution)
        row = int((y - origin.y) / resolution)
        if col < 0 or row < 0 or col >= message.info.width or row >= message.info.height:
            return None
        # Occupancy grids are stored row-major from the bottom-left origin;
        # PNG rows start at the top, so flip vertically.
        px = int(col * scale)
        py = int((message.info.height - 1 - row) * scale)
        return (
            max(0, min(width - 1, px)),
            max(0, min(height - 1, py)),
            yaw,
        )

    def _draw_robot(
        self,
        pixels: bytearray,
        width: int,
        height: int,
        pose: tuple[int, int, float],
    ) -> None:
        """Draw a simple robot marker pointing along the robot yaw."""
        cx, cy, yaw = pose
        size = max(4, min(width, height) // 35)
        points = [
            (
                int(cx + size * math.cos(yaw)),
                int(cy - size * math.sin(yaw)),
            ),
            (
                int(cx + size * 0.55 * math.cos(yaw + 2.4)),
                int(cy - size * 0.55 * math.sin(yaw + 2.4)),
            ),
            (
                int(cx + size * 0.55 * math.cos(yaw - 2.4)),
                int(cy - size * 0.55 * math.sin(yaw - 2.4)),
            ),
        ]
        for px, py in points:
            for dy in range(-1, 2):
                for dx in range(-1, 2):
                    x = px + dx
                    y = py + dy
                    if 0 <= x < width and 0 <= y < height:
                        pixels[y * width + x] = 40
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                x = cx + dx
                y = cy + dy
                if 0 <= x < width and 0 <= y < height:
                    pixels[y * width + x] = 220

    def _render_map_png(self, message: OccupancyGrid) -> tuple[bytes, dict[str, Any]]:
        """Convert an OccupancyGrid into a compact grayscale PNG."""
        src_w = int(message.info.width)
        src_h = int(message.info.height)
        if src_w <= 0 or src_h <= 0:
            raise ValueError('empty map')
        scale = min(1.0, self._map_max_side / float(max(src_w, src_h)))
        width = max(1, int(round(src_w * scale)))
        height = max(1, int(round(src_h * scale)))
        data = message.data
        pixels = bytearray(width * height)
        known = 0
        occupied = 0
        for y in range(height):
            src_y = min(src_h - 1, int((height - 1 - y) / scale))
            row_offset = src_y * src_w
            for x in range(width):
                src_x = min(src_w - 1, int(x / scale))
                value = data[row_offset + src_x]
                if value < 0:
                    tone = 110
                elif value >= 65:
                    tone = 20
                    occupied += 1
                    known += 1
                else:
                    tone = 235
                    known += 1
                pixels[y * width + x] = tone
        pose = self._robot_pixel(message, width, height, scale)
        if pose is not None:
            self._draw_robot(pixels, width, height, pose)
        meta = {
            'available': True,
            'width': src_w,
            'height': src_h,
            'resolution': float(message.info.resolution),
            'known_cells': known,
            'occupied_cells': occupied,
            'image_width': width,
            'image_height': height,
            'robot_on_map': pose is not None,
            'age_s': (
                time.monotonic() - self._map_received_at
                if self._map_received_at
                else None
            ),
        }
        return encode_gray_png(width, height, bytes(pixels)), meta

    def _refresh_map_png(self) -> None:
        """Render the latest map for the web UI."""
        with self._map_lock:
            message = self._latest_map
        if message is None:
            return
        try:
            png, meta = self._render_map_png(message)
        except Exception as exc:
            self.get_logger().warning(
                f'Map render failed: {exc}',
                throttle_duration_sec=5.0,
            )
            return
        with self._map_lock:
            self._map_png = png
            self._map_meta = meta

    def _make_handler(self) -> type[BaseHTTPRequestHandler]:
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802
                path = self.path.split('?', 1)[0]
                if path in ('/', '/index.html'):
                    self._send(200, node._html, 'text/html; charset=utf-8')
                    return
                if path == '/api/status':
                    age = (
                        time.monotonic() - node._last_command_at
                        if node._last_command_at
                        else None
                    )
                    with node._map_lock:
                        map_meta = dict(node._map_meta)
                    self._json(
                        200,
                        {
                            'active': node._active,
                            'command_age_s': age,
                            'max_linear_mps': node._max_linear,
                            'max_angular_rps': node._max_angular,
                            'cmd_vel_subscribers':
                                node._publisher.get_subscription_count(),
                            'map': map_meta,
                        },
                    )
                    return
                if path == '/api/map.png':
                    with node._map_lock:
                        png = node._map_png
                    if not png:
                        self._json(404, {'error': 'map not ready'})
                        return
                    self._send(200, png, 'image/png')
                    return
                if path == '/api/maps':
                    try:
                        self._json(200, {'maps': node.list_saved_maps()})
                    except OSError as exc:
                        self._json(500, {'error': str(exc)})
                    return
                if path.startswith('/api/maps/') and path.endswith('/image.png'):
                    name = path[len('/api/maps/'):-len('/image.png')]
                    try:
                        png, meta = node.saved_map_image(name)
                    except (ValueError, FileNotFoundError, OSError) as exc:
                        self._json(404, {'error': str(exc)})
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/png')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(png)))
                    self.send_header('X-Map-Width', str(meta['width']))
                    self.send_header('X-Map-Height', str(meta['height']))
                    self.send_header('X-Map-Resolution', str(meta['resolution']))
                    self.end_headers()
                    self.wfile.write(png)
                    return
                if path.startswith('/api/maps/') and path.endswith('/meta'):
                    name = path[len('/api/maps/'):-len('/meta')]
                    try:
                        self._json(200, node.saved_map_meta(name))
                    except (ValueError, FileNotFoundError, OSError) as exc:
                        self._json(404, {'error': str(exc)})
                    return
                if path.startswith('/api/maps/') and path.endswith('/waypoints'):
                    name = path[len('/api/maps/'):-len('/waypoints')]
                    try:
                        self._json(200, node.load_waypoints(name))
                    except (ValueError, FileNotFoundError, OSError) as exc:
                        self._json(404, {'error': str(exc)})
                    return
                if path.startswith('/api/maps/') and path.endswith('/keepout'):
                    name = path[len('/api/maps/'):-len('/keepout')]
                    try:
                        self._json(200, node.load_keepout(name))
                    except (ValueError, FileNotFoundError, OSError) as exc:
                        self._json(404, {'error': str(exc)})
                    return
                if path == '/api/nav/status':
                    self._json(200, node.nav_status())
                    return
                if path in ('/camera', '/camera/stream'):
                    self._proxy_camera()
                    return
                self._json(404, {'error': 'not found'})

            def do_POST(self) -> None:  # noqa: N802
                path = self.path.split('?', 1)[0]
                if path == '/api/cmd_vel':
                    try:
                        body = self._read_json()
                        node.accept_command(
                            body.get('linear', 0.0),
                            body.get('angular', 0.0),
                            body.get('active', False),
                        )
                    except (ValueError, TypeError, json.JSONDecodeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    self._json(200, {'ok': True})
                    return
                if path == '/api/stop':
                    node.stop(hard=True)
                    self._json(200, {'ok': True})
                    return
                if path == '/api/save_map':
                    try:
                        body = self._read_json()
                        result = node.save_map(body.get('name'))
                    except (ValueError, TypeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    except (OSError, subprocess.SubprocessError) as exc:
                        self._json(500, {'error': str(exc)})
                        return
                    self._json(200, result)
                    return
                if path.startswith('/api/maps/') and path.endswith('/waypoints'):
                    name = path[len('/api/maps/'):-len('/waypoints')]
                    try:
                        body = self._read_json(max_size=262144)
                        result = node.save_waypoints(name, body)
                    except (ValueError, TypeError, json.JSONDecodeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    except (OSError, FileNotFoundError) as exc:
                        self._json(500, {'error': str(exc)})
                        return
                    self._json(200, result)
                    return
                if path.startswith('/api/maps/') and path.endswith('/keepout'):
                    name = path[len('/api/maps/'):-len('/keepout')]
                    try:
                        body = self._read_json(max_size=262144)
                        result = node.save_keepout(name, body)
                    except (ValueError, TypeError, json.JSONDecodeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    except (OSError, FileNotFoundError) as exc:
                        self._json(500, {'error': str(exc)})
                        return
                    self._json(200, result)
                    return
                if path == '/api/nav/start':
                    try:
                        body = self._read_json()
                        result = node.start_nav_stack(body.get('map'))
                    except (ValueError, TypeError, json.JSONDecodeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    except (FileNotFoundError, OSError) as exc:
                        self._json(500, {'error': str(exc)})
                        return
                    self._json(200, result)
                    return
                if path == '/api/nav/stop':
                    self._json(200, node.stop_nav_stack())
                    return
                if path == '/api/nav/initial_pose':
                    try:
                        body = self._read_json()
                        world = node._pixel_to_world(
                            body['map'],
                            float(body['px']),
                            float(body['py']),
                        )
                        result = node.set_initial_pose(
                            world[0], world[1], body.get('yaw', 0.0)
                        )
                    except (ValueError, TypeError, KeyError,
                            FileNotFoundError, json.JSONDecodeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    self._json(200, result)
                    return
                if path == '/api/nav/mission':
                    try:
                        body = self._read_json(max_size=262144)
                        poses = node.build_mission_poses(
                            body.get('map'), body
                        )
                        result = node.run_mission(poses)
                    except (ValueError, TypeError, KeyError,
                            FileNotFoundError, json.JSONDecodeError) as exc:
                        self._json(400, {'error': str(exc)})
                        return
                    self._json(200, result)
                    return
                if path == '/api/nav/cancel':
                    self._json(200, node.cancel_mission())
                    return
                self._json(404, {'error': 'not found'})

            def _proxy_camera(self) -> None:
                try:
                    upstream = request.urlopen(
                        node._camera_stream_url,
                        timeout=4.0,
                    )
                except (error.URLError, TimeoutError, OSError) as exc:
                    self._json(
                        502,
                        {
                            'error': 'camera unavailable',
                            'detail': str(exc),
                        },
                    )
                    return
                try:
                    content_type = (
                        upstream.headers.get('Content-Type')
                        or 'multipart/x-mixed-replace; boundary=frame'
                    )
                    self.send_response(200)
                    self.send_header('Content-Type', content_type)
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Connection', 'close')
                    self.end_headers()
                    while True:
                        chunk = upstream.read(16384)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    return
                finally:
                    upstream.close()

            def _read_json(self, max_size: int = 4096) -> dict[str, Any]:
                size = int(self.headers.get('Content-Length', '0'))
                if size <= 0 or size > max_size:
                    raise ValueError('invalid request size')
                return json.loads(self.rfile.read(size))

            def _json(self, status: int, value: Any) -> None:
                self._send(
                    status,
                    json.dumps(value).encode(),
                    'application/json',
                )

            def _send(
                self,
                status: int,
                body: bytes,
                content_type: str,
            ) -> None:
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, _format: str, *args: Any) -> None:
                return

        return Handler

    def _map_paths(self, name: str) -> tuple[Path, Path, Path]:
        """Return yaml, pgm, and waypoint paths for a validated map name."""
        stem = validate_map_name(name)
        yaml_path = self._map_save_directory / f'{stem}.yaml'
        pgm_path = self._map_save_directory / f'{stem}.pgm'
        waypoints_path = self._map_save_directory / f'{stem}.waypoints.json'
        return yaml_path, pgm_path, waypoints_path

    def list_saved_maps(self) -> list[dict[str, Any]]:
        """List maps that have both YAML metadata and a PGM image."""
        self._map_save_directory.mkdir(parents=True, exist_ok=True)
        maps: list[dict[str, Any]] = []
        for yaml_path in sorted(self._map_save_directory.glob('*.yaml')):
            stem = yaml_path.stem
            if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', stem):
                continue
            try:
                meta = self.saved_map_meta(stem)
            except (ValueError, FileNotFoundError, OSError):
                continue
            maps.append(meta)
        maps.sort(key=lambda item: item.get('mtime', 0), reverse=True)
        return maps

    def saved_map_meta(self, name: str) -> dict[str, Any]:
        """Return metadata for one saved map."""
        yaml_path, pgm_path, waypoints_path = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        values = parse_map_yaml(yaml_path)
        width, height, _ = read_pgm(pgm_path)
        origin = values['origin']
        waypoint_count = 0
        try:
            waypoint_count = len(self.load_waypoints(name)['waypoints'])
        except (ValueError, json.JSONDecodeError, OSError):
            waypoint_count = 0
        return {
            'name': validate_map_name(name),
            'width': width,
            'height': height,
            'resolution': float(values['resolution']),
            'origin': {
                'x': float(origin[0]),
                'y': float(origin[1]),
                'yaw': float(origin[2]) if len(origin) > 2 else 0.0,
            },
            'has_waypoints': waypoints_path.exists(),
            'waypoint_count': waypoint_count,
            'mtime': max(yaml_path.stat().st_mtime, pgm_path.stat().st_mtime),
        }

    def saved_map_image(self, name: str) -> tuple[bytes, dict[str, Any]]:
        """Convert a saved PGM into a PNG preview and return its metadata."""
        yaml_path, pgm_path, _ = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        values = parse_map_yaml(yaml_path)
        width, height, pixels = read_pgm(pgm_path)
        if int(values.get('negate', 0)) == 1:
            pixels = bytes(255 - value for value in pixels)
        meta = {
            'name': validate_map_name(name),
            'width': width,
            'height': height,
            'resolution': float(values['resolution']),
            'origin': {
                'x': float(values['origin'][0]),
                'y': float(values['origin'][1]),
                'yaw': (
                    float(values['origin'][2])
                    if len(values['origin']) > 2
                    else 0.0
                ),
            },
        }
        return encode_gray_png(width, height, pixels), meta

    def load_waypoints(self, name: str) -> dict[str, Any]:
        """Load waypoints for a saved map, or return an empty list."""
        yaml_path, pgm_path, waypoints_path = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        if not waypoints_path.exists():
            return {
                'map': validate_map_name(name),
                'waypoints': [],
                'updated_at': None,
            }
        payload = json.loads(waypoints_path.read_text(encoding='utf-8'))
        if not isinstance(payload, dict):
            raise ValueError('waypoints file is invalid')
        waypoints = payload.get('waypoints', [])
        if not isinstance(waypoints, list):
            raise ValueError('waypoints list is invalid')
        return {
            'map': validate_map_name(name),
            'waypoints': waypoints,
            'updated_at': payload.get('updated_at'),
        }

    def save_waypoints(self, name: str, body: dict[str, Any]) -> dict[str, Any]:
        """Validate and persist multiple waypoints for a saved map."""
        yaml_path, pgm_path, waypoints_path = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        raw_waypoints = body.get('waypoints', [])
        if not isinstance(raw_waypoints, list):
            raise ValueError('waypoints must be a list')
        if len(raw_waypoints) > 200:
            raise ValueError('too many waypoints (max 200)')
        cleaned: list[dict[str, Any]] = []
        for index, item in enumerate(raw_waypoints, start=1):
            if not isinstance(item, dict):
                raise ValueError(f'waypoint {index} is invalid')
            x = float(item.get('x'))
            y = float(item.get('y'))
            yaw = float(item.get('yaw', 0.0))
            if not all(math.isfinite(value) for value in (x, y, yaw)):
                raise ValueError(f'waypoint {index} has non-finite values')
            label = str(item.get('name') or f'WP {index}').strip()[:40]
            if not label:
                label = f'WP {index}'
            cleaned.append(
                {
                    'id': str(item.get('id') or f'wp{index}'),
                    'name': label,
                    'x': x,
                    'y': y,
                    'yaw': yaw,
                }
            )
        payload = {
            'map': validate_map_name(name),
            'updated_at': time.strftime('%Y-%m-%dT%H:%M:%S'),
            'waypoints': cleaned,
        }
        waypoints_path.write_text(
            json.dumps(payload, indent=2) + '\n',
            encoding='utf-8',
        )
        self.get_logger().info(
            f'Saved {len(cleaned)} waypoints for map {name}'
        )
        return {'ok': True, **payload}

    def _keepout_paths(self, name: str) -> tuple[Path, Path, Path]:
        """Return keep-out mask pgm, yaml, and boxes json paths."""
        stem = validate_map_name(name)
        directory = self._map_save_directory
        return (
            directory / f'{stem}.keepout.pgm',
            directory / f'{stem}.keepout.yaml',
            directory / f'{stem}.keepout.json',
        )

    def load_keepout(self, name: str) -> dict[str, Any]:
        """Load keep-out boxes (image-pixel rectangles) for a saved map."""
        yaml_path, pgm_path, _ = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        _, _, boxes_path = self._keepout_paths(name)
        if not boxes_path.exists():
            return {'map': validate_map_name(name), 'boxes': []}
        payload = json.loads(boxes_path.read_text(encoding='utf-8'))
        boxes = payload.get('boxes', []) if isinstance(payload, dict) else []
        return {'map': validate_map_name(name), 'boxes': boxes}

    def save_keepout(self, name: str, body: dict[str, Any]) -> dict[str, Any]:
        """Rasterize keep-out rectangles into a Nav2 filter mask."""
        yaml_path, pgm_path, _ = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        values = parse_map_yaml(yaml_path)
        width, height, _ = read_pgm(pgm_path)
        raw_boxes = body.get('boxes', [])
        if not isinstance(raw_boxes, list):
            raise ValueError('boxes must be a list')
        if len(raw_boxes) > 100:
            raise ValueError('too many keep-out boxes (max 100)')

        mask = bytearray(b'\xff' * (width * height))
        cleaned: list[dict[str, int]] = []
        for index, box in enumerate(raw_boxes, start=1):
            if not isinstance(box, dict):
                raise ValueError(f'box {index} is invalid')
            x = int(round(float(box.get('x', 0))))
            y = int(round(float(box.get('y', 0))))
            w = int(round(float(box.get('w', 0))))
            h = int(round(float(box.get('h', 0))))
            x0 = max(0, min(width, x))
            y0 = max(0, min(height, y))
            x1 = max(0, min(width, x + w))
            y1 = max(0, min(height, y + h))
            if x1 <= x0 or y1 <= y0:
                continue
            for row in range(y0, y1):
                base = row * width
                for col in range(x0, x1):
                    mask[base + col] = 0
            cleaned.append({'x': x0, 'y': y0, 'w': x1 - x0, 'h': y1 - y0})

        mask_pgm, mask_yaml, boxes_path = self._keepout_paths(name)
        with mask_pgm.open('wb') as handle:
            handle.write(b'P5\n%d %d\n255\n' % (width, height))
            handle.write(bytes(mask))
        origin = values['origin']
        mask_meta = (
            'image: {image}\n'
            'resolution: {res}\n'
            'origin: [{ox}, {oy}, {oyaw}]\n'
            'negate: 0\n'
            'occupied_thresh: 0.65\n'
            'free_thresh: 0.25\n'
            'mode: scale\n'
        ).format(
            image=mask_pgm.name,
            res=float(values['resolution']),
            ox=float(origin[0]),
            oy=float(origin[1]),
            oyaw=float(origin[2]) if len(origin) > 2 else 0.0,
        )
        mask_yaml.write_text(mask_meta, encoding='utf-8')
        boxes_path.write_text(
            json.dumps(
                {
                    'map': validate_map_name(name),
                    'updated_at': time.strftime('%Y-%m-%dT%H:%M:%S'),
                    'boxes': cleaned,
                },
                indent=2,
            )
            + '\n',
            encoding='utf-8',
        )
        self.get_logger().info(
            f'Saved {len(cleaned)} keep-out boxes for map {name}'
        )
        return {
            'ok': True,
            'map': validate_map_name(name),
            'boxes': cleaned,
            'mask': mask_yaml.name,
        }

    def _pixel_to_world(
        self,
        name: str,
        px: float,
        py: float,
    ) -> tuple[float, float]:
        """Convert full-resolution image pixel coords to map-frame meters."""
        yaml_path, pgm_path, _ = self._map_paths(name)
        values = parse_map_yaml(yaml_path)
        _, height, _ = read_pgm(pgm_path)
        resolution = float(values['resolution'])
        origin = values['origin']
        world_x = float(origin[0]) + (float(px) + 0.5) * resolution
        # Image rows start at the top; map rows start at the bottom.
        world_y = float(origin[1]) + (height - float(py) - 0.5) * resolution
        return world_x, world_y

    def nav_status(self) -> dict[str, Any]:
        """Return the current navigation stack and mission state."""
        with self._nav_lock:
            proc = self._nav_proc
            running = proc is not None and proc.poll() is None
            state = dict(self._nav_state)
        state['stack_running'] = running
        state['map'] = self._nav_map
        state['action_server_ready'] = self._nav_action.server_is_ready()
        state['robot'] = self._robot_world_pose()
        return state

    def _robot_world_pose(self) -> dict[str, float] | None:
        """Return the robot pose in the map frame, if TF is available."""
        try:
            transform = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time()
            )
        except TransformException:
            return None
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return {
            'x': transform.transform.translation.x,
            'y': transform.transform.translation.y,
            'yaw': yaw,
        }

    def start_nav_stack(self, name: str) -> dict[str, Any]:
        """Launch AMCL + Nav2 on a saved map, stopping SLAM first."""
        yaml_path, pgm_path, _ = self._map_paths(name)
        if not yaml_path.exists() or not pgm_path.exists():
            raise FileNotFoundError(f'map "{name}" not found')
        _, mask_yaml, _ = self._keepout_paths(name)
        with self._nav_lock:
            if self._nav_proc is not None and self._nav_proc.poll() is None:
                raise ValueError('navigation stack already running')
            # SLAM and AMCL both publish map->odom; SLAM must stop first.
            subprocess.run(
                ['pkill', '-f', 'async_slam_toolbox_node'],
                check=False,
            )
            subprocess.run(
                ['pkill', '-f', 'lifecycle_manager_slam'],
                check=False,
            )
            args = [
                'ros2', 'launch', 'agv_odrive_bridge',
                'agv_navigation.launch.py',
                f'map:={yaml_path}',
            ]
            if mask_yaml.exists():
                args.append(f'keepout_mask:={mask_yaml}')
            self._nav_proc = subprocess.Popen(  # noqa: S603
                args,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            self._nav_map = validate_map_name(name)
            self._nav_state.update(
                {
                    'mission_active': False,
                    'last_result': None,
                    'message': 'navigation stack starting',
                }
            )
        self.get_logger().info(f'Navigation stack started for map {name}')
        return {'ok': True, 'map': validate_map_name(name)}

    def stop_nav_stack(self) -> dict[str, Any]:
        """Cancel any mission and terminate the navigation stack."""
        self.cancel_mission()
        with self._nav_lock:
            proc = self._nav_proc
            self._nav_proc = None
            self._nav_map = None
            self._nav_state.update(
                {
                    'mission_active': False,
                    'message': 'navigation stack stopped',
                }
            )
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=8.0)
            except (ProcessLookupError, PermissionError):
                pass
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
        self.stop(hard=True)
        self.get_logger().info('Navigation stack stopped')
        return {'ok': True}

    def set_initial_pose(self, x: Any, y: Any, yaw: Any) -> dict[str, Any]:
        """Publish an AMCL initial pose estimate in the map frame."""
        px = float(x)
        py = float(y)
        pyaw = float(yaw)
        if not all(math.isfinite(v) for v in (px, py, pyaw)):
            raise ValueError('pose must be finite')
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = px
        message.pose.pose.position.y = py
        qx, qy, qz, qw = _yaw_to_quat(pyaw)
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        covariance = [0.0] * 36
        covariance[0] = 0.25
        covariance[7] = 0.25
        covariance[35] = 0.0685
        message.pose.covariance = covariance
        self._initialpose_pub.publish(message)
        with self._nav_lock:
            self._nav_state['message'] = 'initial pose set'
        return {'ok': True, 'x': px, 'y': py, 'yaw': pyaw}

    def run_mission(
        self,
        poses: list[tuple[float, float, float]],
    ) -> dict[str, Any]:
        """Send a NavigateThroughPoses goal over an ordered pose list."""
        if not poses:
            raise ValueError('no waypoints supplied')
        if not self._nav_action.server_is_ready():
            if not self._nav_action.wait_for_server(timeout_sec=5.0):
                raise ValueError('navigation action server not available')
        goal = NavigateThroughPoses.Goal()
        stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poses:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = stamp
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            qx, qy, qz, qw = _yaw_to_quat(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            goal.poses.append(pose)
        with self._nav_lock:
            self._nav_state.update(
                {
                    'mission_active': True,
                    'last_result': None,
                    'current_waypoint': 0,
                    'total_waypoints': len(poses),
                    'distance_remaining_m': None,
                    'message': 'mission dispatched',
                }
            )
        future = self._nav_action.send_goal_async(
            goal, feedback_callback=self._on_nav_feedback
        )
        future.add_done_callback(self._on_nav_goal_response)
        return {'ok': True, 'waypoints': len(poses)}

    def build_mission_poses(
        self,
        name: str,
        body: dict[str, Any],
    ) -> list[tuple[float, float, float]]:
        """Resolve a mission request into ordered (x, y, yaw) map poses."""
        explicit = body.get('waypoints')
        if isinstance(explicit, list) and explicit:
            poses = []
            for item in explicit:
                poses.append(
                    (
                        float(item['x']),
                        float(item['y']),
                        float(item.get('yaw', 0.0)),
                    )
                )
            return poses
        saved = self.load_waypoints(name)['waypoints']
        by_id = {str(wp.get('id')): wp for wp in saved}
        order = body.get('ids')
        if isinstance(order, list) and order:
            selected = [by_id[str(i)] for i in order if str(i) in by_id]
        else:
            selected = saved
        return [
            (float(wp['x']), float(wp['y']), float(wp.get('yaw', 0.0)))
            for wp in selected
        ]

    def cancel_mission(self) -> dict[str, Any]:
        """Cancel the active navigation goal and stop the base."""
        handle = self._nav_goal_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # cancel is best effort
                self.get_logger().warning(f'Cancel failed: {exc}')
        with self._nav_lock:
            self._nav_state.update(
                {'mission_active': False, 'message': 'mission cancelled'}
            )
        self.stop(hard=True)
        return {'ok': True}

    def _on_nav_goal_response(self, future: Any) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            with self._nav_lock:
                self._nav_state.update(
                    {
                        'mission_active': False,
                        'last_result': 'rejected',
                        'message': 'goal rejected',
                    }
                )
            return
        self._nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_nav_result)

    def _on_nav_feedback(self, feedback_msg: Any) -> None:
        feedback = feedback_msg.feedback
        with self._nav_lock:
            self._nav_state['distance_remaining_m'] = round(
                float(getattr(feedback, 'distance_remaining', 0.0)), 3
            )
            total = self._nav_state.get('total_waypoints', 0)
            remaining = int(getattr(feedback, 'number_of_poses_remaining', 0))
            self._nav_state['current_waypoint'] = max(0, total - remaining)
            self._nav_state['message'] = 'navigating'

    def _on_nav_result(self, future: Any) -> None:
        status = future.result().status
        # 4 == STATUS_SUCCEEDED in action_msgs/GoalStatus.
        outcome = 'succeeded' if status == 4 else f'ended ({status})'
        self._nav_goal_handle = None
        with self._nav_lock:
            self._nav_state.update(
                {
                    'mission_active': False,
                    'last_result': outcome,
                    'message': f'mission {outcome}',
                }
            )
        self.stop()

    def save_map(self, requested_name: Any = None) -> dict[str, Any]:
        """Stop motion and persist the current occupancy grid as PGM + YAML."""
        if self._latest_map is None:
            raise ValueError('map is not ready')
        if requested_name is None or not str(requested_name).strip():
            name = time.strftime('agv_map_%Y%m%d_%H%M%S')
        else:
            name = validate_map_name(str(requested_name).strip())
        if not self._save_lock.acquire(blocking=False):
            raise ValueError('a map save is already in progress')
        try:
            self.stop(hard=True)
            self._map_save_directory.mkdir(parents=True, exist_ok=True)
            prefix = self._map_save_directory / name
            pgm = prefix.with_suffix('.pgm')
            yaml = prefix.with_suffix('.yaml')
            if pgm.exists() or yaml.exists():
                raise ValueError(f'map "{name}" already exists')
            command = [
                'ros2',
                'run',
                'nav2_map_server',
                'map_saver_cli',
                '-f',
                str(prefix),
                '--ros-args',
                '-p',
                'save_map_timeout:=10.0',
            ]
            completed = subprocess.run(
                command,
                capture_output=True,
                check=False,
                text=True,
                timeout=25.0,
            )
            if completed.returncode != 0 or not pgm.exists() or not yaml.exists():
                detail = (completed.stderr or completed.stdout).strip()
                raise subprocess.SubprocessError(
                    f'map save failed: {detail[-500:]}'
                )
            self.get_logger().info(f'Map saved as {prefix}')
            return {
                'ok': True,
                'name': name,
                'directory': str(self._map_save_directory),
                'files': {
                    'pgm': pgm.name,
                    'yaml': yaml.name,
                },
                'bytes': {
                    'pgm': pgm.stat().st_size,
                    'yaml': yaml.stat().st_size,
                },
            }
        finally:
            self._save_lock.release()

    def accept_command(
        self,
        linear: Any,
        angular: Any,
        active: Any,
    ) -> None:
        """Validate and publish one browser dead-man command."""
        linear_value = float(linear)
        angular_value = float(angular)
        if not math.isfinite(linear_value) or not math.isfinite(angular_value):
            raise ValueError('command must be finite')
        if not bool(active):
            self.stop()
            return

        message = Twist()
        message.linear.x = max(
            -self._max_linear,
            min(self._max_linear, linear_value),
        )
        message.angular.z = max(
            -self._max_angular,
            min(self._max_angular, angular_value),
        )
        self._publisher.publish(message)
        self._last_command_at = time.monotonic()
        self._active = True
        self._stopped_for_timeout = False

    def stop(self, hard: bool = False) -> None:
        """Publish zero velocity and optionally invoke the hardware stop API."""
        self._publisher.publish(Twist())
        self._active = False
        self._stopped_for_timeout = True
        if hard:
            try:
                stop_request = request.Request(
                    self._dashboard_stop_url,
                    data=b'{}',
                    headers={'Content-Type': 'application/json'},
                    method='POST',
                )
                request.urlopen(stop_request, timeout=0.4).read()
            except Exception as exc:  # hardware stop is best effort
                self.get_logger().warning(f'Hardware stop request failed: {exc}')

    def _watchdog(self) -> None:
        if (
            self._active
            and time.monotonic() - self._last_command_at > self._timeout
        ):
            self.get_logger().warning('Joystick command timed out; stopping')
            self.stop(hard=True)

    def destroy_node(self) -> bool:
        self.stop(hard=True)
        self._httpd.shutdown()
        self._httpd.server_close()
        self._http_thread.join(timeout=1.0)
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    """Run the ROS node and HTTP server."""
    rclpy.init(args=args)
    node = MappingWebServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
