#!/usr/bin/env python3
"""Lightweight MJPEG + snapshot camera server for the AGV Drive HUD."""

from __future__ import annotations

import os
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import cv2  # type: ignore
except ImportError:
    cv2 = None

HOST = os.environ.get('CAMERA_HOST', '0.0.0.0')
PORT = int(os.environ.get('CAMERA_PORT', '8080'))
DEVICE = int(os.environ.get('CAMERA_DEVICE', '0'))
WIDTH = int(os.environ.get('CAMERA_WIDTH', '640'))
HEIGHT = int(os.environ.get('CAMERA_HEIGHT', '360'))
FPS = float(os.environ.get('CAMERA_FPS', '10'))
JPEG_QUALITY = int(os.environ.get('CAMERA_JPEG_QUALITY', '60'))
BOUNDARY = b'--frame'


class _StreamState:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._jpeg = b''
        self._stop = threading.Event()
        self._clients = 0

    def set_jpeg(self, data: bytes) -> None:
        with self._lock:
            self._jpeg = data

    def get_jpeg(self) -> bytes:
        with self._lock:
            return self._jpeg


STATE = _StreamState()


def _capture_loop() -> None:
    if cv2 is None:
        return
    period = 1.0 / max(1.0, FPS)
    while not STATE._stop.is_set():
        cap = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap = cv2.VideoCapture(DEVICE)
        if not cap.isOpened():
            time.sleep(1.0)
            continue
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
            cap.set(cv2.CAP_PROP_FPS, FPS)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while not STATE._stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    time.sleep(0.05)
                    break
                height, width = frame.shape[:2]
                if width != WIDTH or height != HEIGHT:
                    frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
                ok, buf = cv2.imencode(
                    '.jpg',
                    frame,
                    [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY],
                )
                if ok:
                    STATE.set_jpeg(buf.tobytes())
                time.sleep(period)
        finally:
            cap.release()
        time.sleep(0.5)


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, fmt: str, *args) -> None:
        return

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split('?', 1)[0]
        if path in ('/snapshot', '/frame.jpg'):
            self._send_snapshot()
            return
        if path in ('/stream', '/'):
            self._send_mjpeg()
            return
        self.send_error(HTTPStatus.NOT_FOUND)

    def _send_snapshot(self) -> None:
        jpeg = STATE.get_jpeg()
        if not jpeg:
            self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, 'camera warming up')
            return
        try:
            self.send_response(HTTPStatus.OK)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(jpeg)))
            self.send_header('Cache-Control', 'no-store, no-cache')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.wfile.write(jpeg)
        except (BrokenPipeError, ConnectionResetError):
            return

    def _send_mjpeg(self) -> None:
        try:
            self.send_response(HTTPStatus.OK)
            self.send_header(
                'Content-Type',
                'multipart/x-mixed-replace; boundary=frame',
            )
            self.send_header('Cache-Control', 'no-store, no-cache')
            self.send_header('Connection', 'close')
            self.end_headers()
            last = b''
            while not STATE._stop.is_set():
                jpeg = STATE.get_jpeg()
                if not jpeg or jpeg is last:
                    time.sleep(0.05)
                    continue
                last = jpeg
                header = (
                    BOUNDARY + b'\r\n'
                    b'Content-Type: image/jpeg\r\n'
                    + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                )
                self.wfile.write(header)
                self.wfile.write(jpeg)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
                time.sleep(1.0 / max(1.0, FPS))
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            return


def main() -> None:
    if cv2 is None:
        raise SystemExit('opencv-python (cv2) required for camera stream')
    threading.Thread(target=_capture_loop, name='camera-capture', daemon=True).start()
    # Wait briefly for the first frame so early clients do not get empty streams.
    for _ in range(50):
        if STATE.get_jpeg():
            break
        time.sleep(0.1)
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(
        f'Camera stream on http://{HOST}:{PORT}/stream '
        f'({WIDTH}x{HEIGHT} @ {FPS} FPS, q={JPEG_QUALITY})',
        flush=True,
    )
    try:
        server.serve_forever()
    finally:
        STATE._stop.set()
        server.server_close()


if __name__ == '__main__':
    main()
