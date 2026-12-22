"""Tests for the virtual A-board camera stream used by B-board-in-loop runs."""

from __future__ import annotations

import asyncio

from backend.bridge.camera_link import CameraTcpServer
from backend.bridge.hil_bridge import FpvFrameBroker
from embedded.algo_linux.camera_proto import CameraFrameParser, encode_camera_frame
from embedded.algo_linux.hal_cam import ABoardCameraHAL


def test_camera_frame_protocol_round_trip_and_crc() -> None:
    raw = encode_camera_frame(7, 1234, b"jpeg-bytes")
    parser = CameraFrameParser()
    assert parser.feed(raw[:5]) == []
    assert parser.feed(raw[5:]) == [(7, 1234, b"jpeg-bytes")]
    assert parser.rx_ok == 1

    bad = bytearray(raw)
    bad[-1] ^= 0xFF
    parser.feed(bytes(bad))
    assert parser.rx_bad_crc == 1


def test_virtual_a_camera_endpoint_feeds_b_board_client() -> None:
    async def scenario() -> None:
        broker = FpvFrameBroker()
        server = CameraTcpServer(broker, port=0)
        port = await server.start()
        camera = ABoardCameraHAL("127.0.0.1", port, timeout_s=0.5)
        try:
            camera.connect()
            await asyncio.sleep(0.01)
            broker.push_frame(b"frame-from-virtual-a")
            await asyncio.sleep(0.01)
            jpeg = await asyncio.to_thread(camera.read_jpeg)
            assert jpeg == b"frame-from-virtual-a"
        finally:
            camera.close()
            await server.close()

    asyncio.run(scenario())
