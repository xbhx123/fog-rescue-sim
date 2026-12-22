"""Replay a recorded A-board input log to an external B-board program."""

from __future__ import annotations

import argparse
import asyncio
import json
import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from backend.bridge.camera_link import CameraTcpServer
from backend.bridge.hil_bridge import FpvFrameBroker
from embedded.algo_linux.proto import (
    CMD_STRUCT,
    CTRL_FLAG_SIM_MODE,
    MSG_CMD,
    MSG_TELEM,
    ProtoParser,
    encode_frame,
)

TELEM_STRUCT = struct.Struct("<I6f15fHH")


@dataclass(slots=True)
class ReplayEvent:
    kind: str
    host_monotonic_ns: int
    payload: dict[str, Any]


class ReplayLog:
    """Load and validate the portable A-board boundary log."""

    def __init__(self, root: str | Path) -> None:
        self.root = Path(root)
        manifest_path = self.root / "manifest.json"
        events_path = self.root / "events.ndjson"
        if not manifest_path.is_file() or not events_path.is_file():
            raise FileNotFoundError(f"invalid A-input log: {self.root}")
        self.manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.events: list[ReplayEvent] = []
        for line in events_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            event = json.loads(line)
            self.events.append(
                ReplayEvent(
                    kind=str(event["kind"]),
                    host_monotonic_ns=int(event["host_monotonic_ns"]),
                    payload=event,
                )
            )
        self.events.sort(key=lambda event: event.host_monotonic_ns)
        if not self.events:
            raise ValueError(f"A-input log has no events: {self.root}")
        self.start_ns = self.events[0].host_monotonic_ns
        self.end_ns = self.events[-1].host_monotonic_ns

    def camera_bytes(self, event: ReplayEvent) -> bytes:
        path = event.payload.get("path")
        if event.kind != "camera" or not isinstance(path, str):
            raise ValueError("event is not a camera event")
        return (self.root / path).read_bytes()

    def status(self) -> dict[str, Any]:
        return {
            "root": str(self.root),
            "events": len(self.events),
            "duration_s": round((self.end_ns - self.start_ns) / 1e9, 3),
            "kinds": {
                kind: sum(1 for event in self.events if event.kind == kind)
                for kind in ("sensor", "camera", "actuator")
            },
        }


def sensor_to_telem_frame(event: ReplayEvent) -> bytes:
    """Convert a recorded A-board sensor event to the B-board telemetry frame."""
    if event.kind != "sensor":
        raise ValueError("event is not a sensor event")
    sensor = event.payload["sensors"]
    tof = list(sensor.get("tof_ranges_m", []))
    tof = (tof + [1.20] * 15)[:15]
    payload = TELEM_STRUCT.pack(
        int(sensor.get("sim_time_ms", event.payload.get("sim_time_ms", 0))) & 0xFFFFFFFF,
        float(sensor.get("wheel_speed_mps", 0.0)),
        float(sensor.get("steer_angle_rad", 0.0)),
        float(sensor.get("imu_yaw_rate_rad_s", 0.0)),
        float(sensor.get("imu_pitch_deg", 0.0)),
        float(sensor.get("imu_roll_deg", 0.0)),
        float(sensor.get("imu_accel_z_g", 1.0)),
        *[float(value) for value in tof],
        CTRL_FLAG_SIM_MODE,
        0,
    )
    return encode_frame(MSG_TELEM, int(event.payload.get("seq", 0)), payload)


class ReplayAControlServer:
    """TCP A-board telemetry endpoint that captures B-board commands."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 9100,
        command_log: str | Path | None = None,
    ) -> None:
        self.host = host
        self.port = port
        self.server: asyncio.AbstractServer | None = None
        self.writer: asyncio.StreamWriter | None = None
        self.client_ready = asyncio.Event()
        self.commands: list[dict[str, Any]] = []
        self._parser = ProtoParser()
        self._client_tasks: set[asyncio.Task[None]] = set()
        self._command_file = (
            Path(command_log).open("w", encoding="utf-8") if command_log is not None else None
        )

    async def start(self) -> int:
        self.server = await asyncio.start_server(self._handle_client, self.host, self.port)
        sock = self.server.sockets[0] if self.server.sockets else None
        if sock is not None:
            self.port = int(sock.getsockname()[1])
        return self.port

    async def close(self) -> None:
        server = self.server
        if server is not None:
            server.close()
            self.server = None
        current = asyncio.current_task()
        pending = [task for task in self._client_tasks if task is not current]
        for task in pending:
            task.cancel()
        if pending:
            await asyncio.gather(*pending, return_exceptions=True)
        if self.writer is not None:
            self.writer.close()
            self.writer.transport.abort()
            self.writer = None
        if server is not None:
            await server.wait_closed()
        if self._command_file is not None:
            self._command_file.flush()
            self._command_file.close()
            self._command_file = None

    async def wait_for_client(self, timeout_s: float = 15.0) -> None:
        await asyncio.wait_for(self.client_ready.wait(), timeout=timeout_s)

    async def send(self, frame: bytes) -> None:
        writer = self.writer
        if writer is None or writer.is_closing():
            return
        writer.write(frame)
        await writer.drain()

    async def _handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        task = asyncio.current_task()
        if task is not None:
            self._client_tasks.add(task)
        if self.writer is not None:
            self.writer.close()
            self.writer.transport.abort()
        self.writer = writer
        self._parser = ProtoParser()
        self.client_ready.set()
        try:
            while True:
                data = await reader.read(4096)
                if not data:
                    break
                for msg_type, seq, payload in self._parser.feed(data):
                    if msg_type != MSG_CMD or len(payload) != CMD_STRUCT.size:
                        continue
                    target_v, target_steer, flags, fps_x10 = CMD_STRUCT.unpack(payload)
                    event = {
                        "host_monotonic_ns": time.monotonic_ns(),
                        "kind": "command",
                        "seq": seq,
                        "target_v_mps": target_v,
                        "target_steer_rad": target_steer,
                        "flags": flags,
                        "algo_fps_x10": fps_x10,
                    }
                    self.commands.append(event)
                    if self._command_file is not None:
                        self._command_file.write(
                            json.dumps(event, separators=(",", ":")) + "\n"
                        )
                        self._command_file.flush()
        except (ConnectionError, asyncio.CancelledError):
            pass
        finally:
            if self.writer is writer:
                self.writer = None
            writer.close()
            writer.transport.abort()
            if task is not None:
                self._client_tasks.discard(task)


class ReplayAService:
    """Serve one recorded A-board run to B-board software."""

    def __init__(
        self,
        log: ReplayLog,
        control: ReplayAControlServer,
        camera: CameraTcpServer,
        *,
        speed: float = 1.0,
    ) -> None:
        if speed <= 0.0:
            raise ValueError("replay speed must be positive")
        self.log = log
        self.control = control
        self.camera = camera
        self.speed = speed
        self.replayed_events = 0

    async def run(self, wait_for_client: bool = True) -> None:
        if wait_for_client:
            await self.control.wait_for_client()
        started = time.monotonic()
        for event in self.log.events:
            target = (event.host_monotonic_ns - self.log.start_ns) / 1e9 / self.speed
            remaining = target - (time.monotonic() - started)
            if remaining > 0:
                await asyncio.sleep(remaining)
            if event.kind == "sensor":
                await self.control.send(sensor_to_telem_frame(event))
            elif event.kind == "camera":
                self.camera.broker.push_frame(self.log.camera_bytes(event))
            self.replayed_events += 1


async def _run_cli(args: argparse.Namespace) -> None:
    log = ReplayLog(args.log)
    broker = FpvFrameBroker()
    command_log = Path(args.log) / "replay_commands.ndjson"
    control = ReplayAControlServer(port=args.link_port, command_log=command_log)
    camera = CameraTcpServer(broker, port=args.camera_port)
    service = ReplayAService(log, control, camera, speed=args.speed)
    await control.start()
    await camera.start()
    print(
        f"[replay_a] log={args.log} link=tcp://127.0.0.1:{control.port} "
        f"camera=a-tcp://127.0.0.1:{camera.port} speed={args.speed:g}",
        flush=True,
    )
    try:
        await service.run(wait_for_client=True)
        await asyncio.sleep(0.2)
        print(
            f"[replay_a] complete events={service.replayed_events} commands={len(control.commands)}",
            flush=True,
        )
    finally:
        await camera.close()
        await control.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Replay A-board input log to B-board software")
    parser.add_argument("--log", required=True, help="A_INPUT_LOG_DIR produced by fog-rescue-sim")
    parser.add_argument("--link-port", type=int, default=9100)
    parser.add_argument("--camera-port", type=int, default=9200)
    parser.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    args = parser.parse_args()
    try:
        asyncio.run(_run_cli(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
