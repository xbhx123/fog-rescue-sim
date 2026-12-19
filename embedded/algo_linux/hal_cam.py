"""Camera HAL: swap seamlessly between fog-rescue-sim HTTP/WS stream and real V4L2 camera."""

from __future__ import annotations

import urllib.error
import urllib.request
from abc import ABC, abstractmethod


class CameraHAL(ABC):
    """Unified camera interface returning raw JPEG frame bytes (or None if unavailable)."""

    @abstractmethod
    def read_jpeg(self) -> bytes | None: ...

    def close(self) -> None:
        return None


class SimCameraHAL(CameraHAL):
    """Reads delayed 720x540 FPV JPEG frames served by fog-rescue-sim."""

    def __init__(self, sim_http_base: str = "http://127.0.0.1:8765", timeout_s: float = 0.25) -> None:
        self.url = sim_http_base.rstrip("/") + "/api/fpv/latest.jpg"
        self.timeout_s = timeout_s

    def read_jpeg(self) -> bytes | None:
        try:
            with urllib.request.urlopen(self.url, timeout=self.timeout_s) as resp:
                if resp.status == 200:
                    return resp.read()
        except (urllib.error.URLError, TimeoutError, OSError):
            return None
        return None


class V4L2CameraHAL(CameraHAL):
    """Template for real Linux camera (e.g. Loongson /dev/video0 via OpenCV or v4l2-ctl)."""

    def __init__(self, device: str = "/dev/video0", width: int = 720, height: int = 540) -> None:
        self.device = device
        self.width = width
        self.height = height

    def read_jpeg(self) -> bytes | None:
        # TODO on real car: open cv2.VideoCapture(self.device) (no MCU camera!) and encode/return frame.
        return None
