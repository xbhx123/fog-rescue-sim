"""A-board camera stream protocol shared by the simulator and B-board software."""

from __future__ import annotations

import struct

from embedded.algo_linux.proto import crc16_ccitt

CAMERA_MAGIC = b"FRCA"
CAMERA_VERSION = 1
CAMERA_HEADER = struct.Struct("<4sBBHIII")
CAMERA_CRC = struct.Struct("<H")
CAMERA_MAX_FRAME_BYTES = 2_000_000


def encode_camera_frame(seq: int, timestamp_ms: int, jpeg: bytes) -> bytes:
    """Encode one length-delimited JPEG frame for the A-to-B camera channel."""
    if not jpeg or len(jpeg) > CAMERA_MAX_FRAME_BYTES:
        raise ValueError("camera frame must be between 1 byte and 2 MB")
    header = CAMERA_HEADER.pack(
        CAMERA_MAGIC,
        CAMERA_VERSION,
        0,
        0,
        int(seq) & 0xFFFFFFFF,
        int(timestamp_ms) & 0xFFFFFFFF,
        len(jpeg),
    )
    body = header + jpeg
    return body + CAMERA_CRC.pack(crc16_ccitt(body))


class CameraFrameParser:
    """Streaming parser for the A-board camera TCP channel."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.rx_ok = 0
        self.rx_bad_crc = 0
        self.rx_bad_header = 0

    def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
        self._buf.extend(data)
        out: list[tuple[int, int, bytes]] = []
        header_size = CAMERA_HEADER.size
        crc_size = CAMERA_CRC.size

        while True:
            if len(self._buf) < header_size:
                break
            if self._buf[:4] != CAMERA_MAGIC:
                idx = self._buf.find(CAMERA_MAGIC)
                if idx < 0:
                    del self._buf[:-3]
                else:
                    del self._buf[:idx]
                continue

            magic, version, _flags, _reserved, seq, timestamp_ms, payload_len = (
                CAMERA_HEADER.unpack_from(self._buf)
            )
            if magic != CAMERA_MAGIC or version != CAMERA_VERSION or payload_len > CAMERA_MAX_FRAME_BYTES:
                self.rx_bad_header += 1
                del self._buf[:4]
                continue

            total = header_size + payload_len + crc_size
            if len(self._buf) < total:
                break

            frame = bytes(self._buf[:total])
            del self._buf[:total]
            rx_crc = CAMERA_CRC.unpack_from(frame, total - crc_size)[0]
            if crc16_ccitt(frame[:-crc_size]) != rx_crc:
                self.rx_bad_crc += 1
                continue

            self.rx_ok += 1
            out.append((seq, timestamp_ms, frame[header_size:-crc_size]))

        return out
