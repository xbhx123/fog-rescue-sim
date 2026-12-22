"""Recording of the virtual A-board boundary for replay and cross-validation."""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any


class AInputRecorder:
    """Write A-board boundary events as JSONL plus JPEG files."""

    def __init__(self, root: str | Path, *, metadata: dict[str, Any] | None = None) -> None:
        self.root = Path(root)
        self.camera_dir = self.root / "camera"
        self.camera_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = self.root / "events.ndjson"
        self.manifest_path = self.root / "manifest.json"
        self._events = self.events_path.open("w", encoding="utf-8")
        self.event_count = 0
        self.sensor_count = 0
        self.camera_count = 0
        self.actuator_count = 0
        self.started_wall_ms = int(time.time() * 1000)
        manifest = {
            "schema": "fog-rescue-a-input-v1",
            "started_wall_ms": self.started_wall_ms,
            "metadata": metadata or {},
            "events": "events.ndjson",
            "camera_dir": "camera",
        }
        self.manifest_path.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )

    def close(self) -> None:
        if not self._events.closed:
            self._events.flush()
            self._events.close()

    def record_sensor(self, seq: int, sensors: dict[str, Any]) -> None:
        self.sensor_count += 1
        self._write_event(
            {
                "kind": "sensor",
                "seq": int(seq) & 0xFFFFFFFF,
                "sim_time_ms": int(sensors.get("sim_time_ms", 0)),
                "sensors": sensors,
            }
        )

    def record_actuator(self, packet: dict[str, Any]) -> None:
        self.actuator_count += 1
        self._write_event(
            {
                "kind": "actuator",
                "seq": int(packet.get("seq", 0)) & 0xFFFFFFFF,
                "ctrl_time_ms": int(packet.get("ctrl_time_ms", 0)),
                "command": packet,
            }
        )

    def record_camera(self, seq: int, timestamp_ms: int, jpeg: bytes) -> None:
        filename = f"{int(seq) & 0xFFFFFFFF:010d}.jpg"
        (self.camera_dir / filename).write_bytes(jpeg)
        self.camera_count += 1
        self._write_event(
            {
                "kind": "camera",
                "seq": int(seq) & 0xFFFFFFFF,
                "timestamp_ms": int(timestamp_ms) & 0xFFFFFFFF,
                "path": f"camera/{filename}",
                "bytes": len(jpeg),
            }
        )

    def status(self) -> dict[str, Any]:
        return {
            "enabled": True,
            "root": str(self.root),
            "events": self.event_count,
            "sensors": self.sensor_count,
            "camera": self.camera_count,
            "actuators": self.actuator_count,
        }

    def _write_event(self, event: dict[str, Any]) -> None:
        event["host_monotonic_ns"] = time.monotonic_ns()
        self._events.write(json.dumps(event, ensure_ascii=False, separators=(",", ":")) + "\n")
        self._events.flush()
        self.event_count += 1
