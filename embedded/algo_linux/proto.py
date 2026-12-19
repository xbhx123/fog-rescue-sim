"""Byte-compatible binary protocol matching embedded/ctrl_rtos/include/proto.h."""

from __future__ import annotations

import struct
from dataclasses import dataclass

SYNC_0 = 0xAA
SYNC_1 = 0x55

MSG_CMD = 0x10
MSG_TELEM = 0x20

TOF_BEAMS = 15

CTRL_FLAG_WATCHDOG_ESTOP = 1 << 0
CTRL_FLAG_TOF_STOP = 1 << 1
CTRL_FLAG_ALGO_LINK_OK = 1 << 2
CTRL_FLAG_SIM_MODE = 1 << 3

CMD_STRUCT = struct.Struct("<2fHH")          # 12 bytes
TELEM_STRUCT = struct.Struct("<I6f15fHH")    # 92 bytes


def crc16_ccitt(data: bytes) -> int:
    """CRC16-CCITT (poly=0x1021, init=0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(slots=True)
class CmdMsg:
    target_v_mps: float
    target_steer_rad: float
    flags: int = 0
    algo_fps_x10: int = 300


@dataclass(slots=True)
class TelemMsg:
    tick_ms: int
    wheel_v_mps: float
    steer_rad: float
    yaw_rate_rad_s: float
    pitch_deg: float
    roll_deg: float
    accel_z_g: float
    tof_ranges_m: list[float]
    ctrl_flags: int
    seq: int = 0


def encode_frame(msg_type: int, seq: int, payload: bytes) -> bytes:
    header = struct.pack("<BBBBH", SYNC_0, SYNC_1, msg_type & 0xFF, len(payload), seq & 0xFFFF)
    body = header + payload
    crc = crc16_ccitt(body)
    return body + struct.pack("<H", crc)


def encode_cmd(cmd: CmdMsg, seq: int) -> bytes:
    payload = CMD_STRUCT.pack(
        float(cmd.target_v_mps),
        float(cmd.target_steer_rad),
        int(cmd.flags) & 0xFFFF,
        int(cmd.algo_fps_x10) & 0xFFFF,
    )
    return encode_frame(MSG_CMD, seq, payload)


def decode_telem(payload: bytes, seq: int = 0) -> TelemMsg | None:
    if len(payload) != TELEM_STRUCT.size:
        return None
    unpacked = TELEM_STRUCT.unpack(payload)
    return TelemMsg(
        tick_ms=unpacked[0],
        wheel_v_mps=unpacked[1],
        steer_rad=unpacked[2],
        yaw_rate_rad_s=unpacked[3],
        pitch_deg=unpacked[4],
        roll_deg=unpacked[5],
        accel_z_g=unpacked[6],
        tof_ranges_m=list(unpacked[7:22]),
        ctrl_flags=unpacked[22],
        seq=seq,
    )


class ProtoParser:
    """Streaming byte-by-byte parser resilient to fragmentation, noise & CRC errors."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.rx_ok = 0
        self.rx_bad_crc = 0

    def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
        """Returns list of (msg_type, seq, payload) valid frames."""
        out: list[tuple[int, int, bytes]] = []
        self._buf.extend(data)

        while True:
            # Scan for sync header 0xAA 0x55
            if len(self._buf) < 2:
                break
            if self._buf[0] != SYNC_0 or self._buf[1] != SYNC_1:
                idx = self._buf.find(bytes([SYNC_0]))
                if idx == -1:
                    self._buf.clear()
                    break
                if idx > 0:
                    del self._buf[:idx]
                    continue
                # buf[0] == SYNC_0 and buf[1] != SYNC_1
                del self._buf[:1]
                continue

            if len(self._buf) < 6:
                break
            msg_type = self._buf[2]
            plen = self._buf[3]
            if plen > 128:
                del self._buf[:2]
                continue
            total = 6 + plen + 2
            if len(self._buf) < total:
                break

            frame = bytes(self._buf[:total])
            del self._buf[:total]
            calc = crc16_ccitt(frame[:-2])
            rx_crc = struct.unpack_from("<H", frame, total - 2)[0]
            if calc != rx_crc:
                self.rx_bad_crc += 1
                continue

            seq = struct.unpack_from("<H", frame, 4)[0]
            payload = frame[6:-2]
            self.rx_ok += 1
            out.append((msg_type, seq, payload))

        return out
