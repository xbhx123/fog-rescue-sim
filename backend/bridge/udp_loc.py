"""Optional UDP localization adapter (port 9000, aligned with X-Verse main_config.json)
for future connection to official PC camera / IR LED pose streams.
"""

from __future__ import annotations

import json
import socket
from dataclasses import dataclass


@dataclass(frozen=True)
class ExternalPosePacket:
    x_m: float
    y_m: float
    yaw_rad: float
    seq: int
    timestamp_s: float
    source: str = "udp_9000"


def parse_udp_pose_payload(raw: bytes | str) -> ExternalPosePacket:
    """Parse JSON UDP localization packet {x, y, yaw, seq, timestamp}."""
    text = raw.decode("utf-8") if isinstance(raw, bytes) else raw
    data = json.loads(text)
    return ExternalPosePacket(
        x_m=float(data["x"]),
        y_m=float(data["y"]),
        yaw_rad=float(data["yaw"]),
        seq=int(data.get("seq", 0)),
        timestamp_s=float(data.get("timestamp", 0.0)),
        source=str(data.get("source", "udp_9000")),
    )


class UdpLocalizationAdapter:
    """Non-blocking UDP socket listener on port 9000."""

    def __init__(self, host: str = "0.0.0.0", port: int = 9000) -> None:
        self.host = host
        self.port = port
        self._sock: socket.socket | None = None
        self.latest_pose: ExternalPosePacket | None = None

    def bind(self) -> None:
        if self._sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.bind((self.host, self.port))
            self._sock = sock

    def poll(self) -> ExternalPosePacket | None:
        if self._sock is None:
            return self.latest_pose
        while True:
            try:
                data, _ = self._sock.recvfrom(4096)
                self.latest_pose = parse_udp_pose_payload(data)
            except BlockingIOError:
                break
            except (json.JSONDecodeError, KeyError, ValueError):
                continue
        return self.latest_pose

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None
