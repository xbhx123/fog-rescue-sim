"""Camera HAL for simulator HTTP, virtual/real A-board stream, and V4L2 camera."""

from __future__ import annotations

import http.client
import socket
import urllib.parse
from abc import ABC, abstractmethod

from embedded.algo_linux.camera_proto import (
    CameraFrameParser,
)


class CameraHAL(ABC):
    """Unified camera interface returning raw JPEG frame bytes (or None if unavailable)."""

    @abstractmethod
    def read_jpeg(self) -> bytes | None: ...

    def close(self) -> None:
        return None


class SimCameraHAL(CameraHAL):
    """Reads delayed 720x540 FPV JPEG frames via persistent HTTP keep-alive connection."""

    def __init__(self, sim_http_base: str = "http://127.0.0.1:8765", timeout_s: float = 0.25) -> None:
        parsed = urllib.parse.urlparse(sim_http_base)
        self.host = parsed.hostname or "127.0.0.1"
        self.port = parsed.port or (443 if parsed.scheme == "https" else 80)
        self.scheme = parsed.scheme or "http"
        self.path = parsed.path.rstrip("/") + "/api/fpv/latest.jpg"
        self.timeout_s = timeout_s
        self._conn: http.client.HTTPConnection | None = None

    def _ensure_conn(self) -> http.client.HTTPConnection:
        if self._conn is None:
            cls = http.client.HTTPSConnection if self.scheme == "https" else http.client.HTTPConnection
            self._conn = cls(self.host, self.port, timeout=self.timeout_s)
        return self._conn

    def read_jpeg(self) -> bytes | None:
        for _ in range(2):
            try:
                conn = self._ensure_conn()
                conn.request("GET", self.path, headers={"Connection": "keep-alive"})
                resp = conn.getresponse()
                data = resp.read()
                if resp.status == 200 and data:
                    return data
                return None
            except (http.client.HTTPException, OSError, TimeoutError):
                self.close()
        return None

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except OSError:
                pass
            self._conn = None


class ABoardCameraHAL(CameraHAL):
    """Reads the camera stream exposed by a real or virtual A-board."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9200, timeout_s: float = 0.25) -> None:
        self.host = host
        self.port = port
        self.timeout_s = timeout_s
        self._sock: socket.socket | None = None
        self._parser = CameraFrameParser()
        self._pending: list[bytes] = []

    def connect(self) -> None:
        if self._sock is not None:
            return
        sock = socket.create_connection((self.host, self.port), timeout=3.0)
        sock.settimeout(self.timeout_s)
        self._sock = sock

    def read_jpeg(self) -> bytes | None:
        if self._sock is None:
            return None
        if self._pending:
            return self._pending.pop(0)
        try:
            data = self._sock.recv(256 * 1024)
            if not data:
                self.close()
                return None
            frames = self._parser.feed(data)
            if frames:
                self._pending.extend(frame[2] for frame in frames[1:])
                return frames[0][2]
            return None
        except (OSError, TimeoutError):
            return None

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None
        self._parser = CameraFrameParser()
        self._pending.clear()


class V4L2CameraHAL(CameraHAL):
    """Template for real Linux camera (e.g. Loongson /dev/video0 via OpenCV or v4l2-ctl)."""

    def __init__(self, device: str = "/dev/video0", width: int = 720, height: int = 540) -> None:
        self.device = device
        self.width = width
        self.height = height

    def read_jpeg(self) -> bytes | None:
        # TODO on real car: open cv2.VideoCapture(self.device) (no MCU camera!) and encode/return frame.
        return None


def create_camera(uri: str) -> CameraHAL:
    """Create a camera HAL from ``a-tcp://host:port`` or an HTTP simulator base URL."""
    if uri.startswith("a-tcp://"):
        host, port_s = uri[len("a-tcp://"):].rsplit(":", 1)
        camera = ABoardCameraHAL(host, int(port_s))
        camera.connect()
        return camera
    return SimCameraHAL(uri)
