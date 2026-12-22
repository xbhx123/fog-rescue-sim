"""Tests for replaying recorded A-board inputs to B-board software."""

from __future__ import annotations

import json
import asyncio

import pytest

from backend.bridge.camera_link import CameraTcpServer
from backend.bridge.hil_bridge import FpvFrameBroker
from backend.bridge.replay_a import ReplayLog, sensor_to_telem_frame
from backend.bridge.replay_a import ReplayAControlServer, ReplayAService
from embedded.algo_linux.proto import MSG_TELEM, CmdMsg, ProtoParser, encode_cmd
from embedded.algo_linux.proto import MSG_TELEM, ProtoParser, TELEM_STRUCT, decode_telem


def test_replay_log_and_sensor_telemetry_conversion(tmp_path) -> None:
    (tmp_path / "camera").mkdir()
    (tmp_path / "manifest.json").write_text(
        json.dumps({"schema": "fog-rescue-a-input-v1"}),
        encoding="utf-8",
    )
    event = {
        "kind": "sensor",
        "seq": 12,
        "host_monotonic_ns": 100,
        "sim_time_ms": 40,
        "sensors": {
            "sim_time_ms": 40,
            "wheel_speed_mps": 0.25,
            "steer_angle_rad": 0.1,
            "imu_yaw_rate_rad_s": -0.2,
            "imu_pitch_deg": 1.0,
            "imu_roll_deg": -0.5,
            "imu_accel_z_g": 1.02,
            "tof_ranges_m": [0.4] * 15,
        },
    }
    (tmp_path / "events.ndjson").write_text(json.dumps(event) + "\n", encoding="utf-8")
    log = ReplayLog(tmp_path)
    assert log.status()["kinds"]["sensor"] == 1

    parser = ProtoParser()
    frames = parser.feed(sensor_to_telem_frame(log.events[0]))
    assert len(frames) == 1
    msg_type, seq, payload = frames[0]
    assert msg_type == MSG_TELEM
    assert seq == 12
    assert len(payload) == TELEM_STRUCT.size
    telem = decode_telem(payload, seq)
    assert telem is not None
    assert telem.tick_ms == 40
    assert telem.wheel_v_mps == 0.25
    assert telem.tof_ranges_m == pytest.approx([0.4] * 15)


def test_replay_service_streams_telemetry_and_captures_b_command(tmp_path) -> None:
    async def scenario() -> None:
        (tmp_path / "camera").mkdir()
        (tmp_path / "manifest.json").write_text(
            json.dumps({"schema": "fog-rescue-a-input-v1"}),
            encoding="utf-8",
        )
        sensor = {
            "kind": "sensor",
            "seq": 1,
            "host_monotonic_ns": 0,
            "sim_time_ms": 0,
            "sensors": {"sim_time_ms": 0, "tof_ranges_m": [1.2] * 15},
        }
        (tmp_path / "events.ndjson").write_text(json.dumps(sensor) + "\n", encoding="utf-8")
        log = ReplayLog(tmp_path)
        control = ReplayAControlServer(port=0)
        camera = CameraTcpServer(FpvFrameBroker(), port=0)
        await control.start()
        await camera.start()
        reader, writer = await asyncio.open_connection("127.0.0.1", control.port)
        service = ReplayAService(log, control, camera)
        try:
            task = asyncio.create_task(service.run())
            frame = await reader.read(256)
            parser = ProtoParser()
            parsed = parser.feed(frame)
            assert parsed and parsed[0][0] == MSG_TELEM
            writer.write(encode_cmd(CmdMsg(0.3, 0.1), 9))
            await writer.drain()
            await task
            await asyncio.sleep(0.01)
            assert control.commands and control.commands[0]["seq"] == 9
        finally:
            writer.close()
            writer.transport.abort()
            await camera.close()
            await control.close()

    asyncio.run(scenario())
