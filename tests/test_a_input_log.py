"""Tests for A-board boundary recording."""

from __future__ import annotations

import json

from backend.bridge.a_input_log import AInputRecorder


def test_a_input_recorder_writes_manifest_events_and_camera(tmp_path) -> None:
    recorder = AInputRecorder(tmp_path, metadata={"mode": "test"})
    recorder.record_sensor(3, {"sim_time_ms": 40, "wheel_speed_mps": 0.2, "tof_ranges_m": [1.2] * 15})
    recorder.record_actuator(
        {
            "seq": 4,
            "ctrl_time_ms": 50,
            "target_v_mps": 0.3,
            "target_steer_rad": 0.1,
        }
    )
    recorder.record_camera(5, 60, b"\xff\xd8fake\xff\xd9")
    recorder.close()

    manifest = json.loads((tmp_path / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["schema"] == "fog-rescue-a-input-v1"
    assert manifest["metadata"]["mode"] == "test"
    events = [
        json.loads(line)
        for line in (tmp_path / "events.ndjson").read_text(encoding="utf-8").splitlines()
    ]
    assert [event["kind"] for event in events] == ["sensor", "actuator", "camera"]
    assert events[-1]["path"].startswith("camera/")
    assert (tmp_path / events[-1]["path"]).read_bytes() == b"\xff\xd8fake\xff\xd9"
