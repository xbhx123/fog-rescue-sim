"""UDP hardware-bus HIL bridge + delayed FPV JPEG broker for dual-node SIL/HIL."""

from __future__ import annotations

import asyncio
import struct
import time
from collections import deque
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from backend.bridge.a_input_log import AInputRecorder
    from backend.core.engine import SimulationEngine

HIL_MAGIC = 0x4652  # "FR" (Fog Rescue)
HIL_MSG_SENSOR = 0x01
HIL_MSG_ACTUATOR = 0x02

# Sim -> Ctrl (98 bytes packed): magic, type, flags, seq, sim_time_ms, 6 floats, 15 ToF floats, crc16
SENSOR_STRUCT = struct.Struct("<HBBII6f15fH")
# Ctrl -> Sim (24 bytes packed): magic, type, ctrl_flags, seq, ctrl_time_ms, 2 floats, reserved, crc16
ACTUATOR_STRUCT = struct.Struct("<HBBII2fHH")

SENSOR_FLAG_FOG_ACTIVE = 1 << 0
SENSOR_FLAG_ON_BUMPY = 1 << 1
SENSOR_FLAG_ON_MOUND = 1 << 2
SENSOR_FLAG_OBSTACLE_HIT = 1 << 3
SENSOR_FLAG_PED_HIT = 1 << 4


def crc16_ccitt(data: bytes) -> int:
    """Standard CRC16-CCITT (poly=0x1021, init=0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_sensor_pkt(seq: int, sensors: dict[str, Any]) -> bytes:
    tof = list(sensors.get("tof_ranges_m", []))
    if len(tof) < 15:
        tof.extend([1.20] * (15 - len(tof)))
    tof = tof[:15]
    raw_no_crc = struct.pack(
        "<HBBII6f15f",
        HIL_MAGIC,
        HIL_MSG_SENSOR,
        int(sensors.get("flags", 0)) & 0xFF,
        int(seq) & 0xFFFFFFFF,
        int(sensors.get("sim_time_ms", 0)) & 0xFFFFFFFF,
        float(sensors.get("wheel_speed_mps", 0.0)),
        float(sensors.get("steer_angle_rad", 0.0)),
        float(sensors.get("imu_yaw_rate_rad_s", 0.0)),
        float(sensors.get("imu_pitch_deg", 0.0)),
        float(sensors.get("imu_roll_deg", 0.0)),
        float(sensors.get("imu_accel_z_g", 1.0)),
        *[float(x) for x in tof],
    )
    crc = crc16_ccitt(raw_no_crc)
    return raw_no_crc + struct.pack("<H", crc)


def unpack_sensor_pkt(data: bytes) -> dict[str, Any] | None:
    if len(data) != SENSOR_STRUCT.size:
        return None
    if crc16_ccitt(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]:
        return None
    unpacked = SENSOR_STRUCT.unpack(data)
    magic, msg_type, flags, seq, sim_time_ms = unpacked[:5]
    if magic != HIL_MAGIC or msg_type != HIL_MSG_SENSOR:
        return None
    return {
        "flags": flags,
        "seq": seq,
        "sim_time_ms": sim_time_ms,
        "wheel_speed_mps": unpacked[5],
        "steer_angle_rad": unpacked[6],
        "imu_yaw_rate_rad_s": unpacked[7],
        "imu_pitch_deg": unpacked[8],
        "imu_roll_deg": unpacked[9],
        "imu_accel_z_g": unpacked[10],
        "tof_ranges_m": list(unpacked[11:26]),
    }


def pack_actuator_pkt(
    seq: int,
    ctrl_time_ms: int,
    target_v_mps: float,
    target_steer_rad: float,
    ctrl_flags: int = 0,
) -> bytes:
    raw_no_crc = struct.pack(
        "<HBBII2fH",
        HIL_MAGIC,
        HIL_MSG_ACTUATOR,
        int(ctrl_flags) & 0xFF,
        int(seq) & 0xFFFFFFFF,
        int(ctrl_time_ms) & 0xFFFFFFFF,
        float(target_v_mps),
        float(target_steer_rad),
        0,
    )
    crc = crc16_ccitt(raw_no_crc)
    return raw_no_crc + struct.pack("<H", crc)


def unpack_actuator_pkt(data: bytes) -> dict[str, Any] | None:
    if len(data) != ACTUATOR_STRUCT.size:
        return None
    if crc16_ccitt(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]:
        return None
    magic, msg_type, ctrl_flags, seq, ctrl_time_ms, target_v, target_steer, _reserved, _crc = (
        ACTUATOR_STRUCT.unpack(data)
    )
    if magic != HIL_MAGIC or msg_type != HIL_MSG_ACTUATOR:
        return None
    return {
        "ctrl_flags": ctrl_flags,
        "seq": seq,
        "ctrl_time_ms": ctrl_time_ms,
        "target_v_mps": target_v,
        "target_steer_rad": target_steer,
    }


class HilUdpProtocol(asyncio.DatagramProtocol):
    """Non-blocking UDP server bridging fog-rescue-sim and external RTOS+C ctrl node."""

    def __init__(
        self,
        engine: SimulationEngine,
        auto_start: bool = False,
        recorder: AInputRecorder | None = None,
    ) -> None:
        self.engine = engine
        self.auto_start = auto_start
        self.recorder = recorder
        self.transport: asyncio.DatagramTransport | None = None
        self.peer_addr: tuple[str, int] | None = None
        self.seq = 0
        self.rx_count = 0
        self.bad_crc_count = 0
        self.last_rx_ts: float | None = None
        self.last_ctrl_flags = 0

    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self.transport = transport  # type: ignore[assignment]

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        pkt = unpack_actuator_pkt(data)
        if pkt is None:
            self.bad_crc_count += 1
            return
        self.peer_addr = addr
        self.rx_count += 1
        self.last_rx_ts = time.monotonic()
        self.last_ctrl_flags = pkt["ctrl_flags"]
        if self.recorder is not None:
            self.recorder.record_actuator(pkt)
        if self.auto_start:
            self.engine.running = True
        self.engine.set_hil_command(
            target_v_mps=pkt["target_v_mps"],
            target_steer_rad=pkt["target_steer_rad"],
            ctrl_flags=pkt["ctrl_flags"],
        )
        # Immediately echo latest physical sensor packet back to ctrl node
        self.send_sensors_to(addr)

    def send_sensors_to(self, addr: tuple[str, int]) -> None:
        if self.transport is None:
            return
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        sensors = self.engine.build_hil_sensor_dict()
        if self.recorder is not None:
            self.recorder.record_sensor(self.seq, sensors)
        raw = pack_sensor_pkt(self.seq, sensors)
        self.transport.sendto(raw, addr)

    def broadcast_sensors(self) -> None:
        if self.peer_addr is None or self.last_rx_ts is None:
            return
        if time.monotonic() - self.last_rx_ts > 3.0:
            return
        self.send_sensors_to(self.peer_addr)

    def status(self) -> dict[str, Any]:
        age = None if self.last_rx_ts is None else round(time.monotonic() - self.last_rx_ts, 3)
        return {
            "peer_connected": age is not None and age < 1.5,
            "peer_addr": f"{self.peer_addr[0]}:{self.peer_addr[1]}" if self.peer_addr else None,
            "rx_count": self.rx_count,
            "bad_crc_count": self.bad_crc_count,
            "last_actuator_age_s": age,
            "last_ctrl_flags": self.last_ctrl_flags,
        }


class FpvFrameBroker:
    """Thread/async-safe JPEG ring buffer with configurable display-pipeline delay."""

    def __init__(self, delay_ms: float = 0.0, max_frames: int = 120) -> None:
        self.delay_ms = max(0.0, min(1000.0, float(delay_ms)))
        self._buf: deque[tuple[float, bytes]] = deque(maxlen=max_frames)
        self._subscribers: set[asyncio.Queue[bytes]] = set()
        self._rx_count = 0
        self._last_rx_ts: float | None = None
        self._fps_window: deque[float] = deque(maxlen=30)

    def set_delay_ms(self, delay_ms: float) -> None:
        self.delay_ms = max(0.0, min(1000.0, float(delay_ms)))

    def push_frame(self, jpeg_bytes: bytes) -> None:
        now = time.monotonic()
        self._buf.append((now * 1000.0, jpeg_bytes))
        self._rx_count += 1
        self._last_rx_ts = now
        self._fps_window.append(now)

        frame_out = self.get_latest_delayed()
        if frame_out is None:
            return
        for q in list(self._subscribers):
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                q.put_nowait(frame_out)
            except asyncio.QueueFull:
                pass

    def get_latest_delayed(self) -> bytes | None:
        if not self._buf:
            return None
        if self.delay_ms <= 0.5:
            return self._buf[-1][1]
        cutoff_ms = time.monotonic() * 1000.0 - self.delay_ms
        chosen = self._buf[0][1]
        for ts_ms, data in self._buf:
            if ts_ms <= cutoff_ms:
                chosen = data
            else:
                break
        return chosen

    def subscribe(self) -> asyncio.Queue[bytes]:
        q: asyncio.Queue[bytes] = asyncio.Queue(maxsize=2)
        self._subscribers.add(q)
        return q

    def unsubscribe(self, q: asyncio.Queue[bytes]) -> None:
        self._subscribers.discard(q)

    def status(self) -> dict[str, Any]:
        fps = 0.0
        if len(self._fps_window) >= 2:
            span = self._fps_window[-1] - self._fps_window[0]
            if span > 1e-3:
                fps = round((len(self._fps_window) - 1) / span, 1)
        age = None if self._last_rx_ts is None else round(time.monotonic() - self._last_rx_ts, 3)
        return {
            "delay_ms": self.delay_ms,
            "rx_count": self._rx_count,
            "fps": fps,
            "subscribers": len(self._subscribers),
            "last_frame_age_s": age,
        }
