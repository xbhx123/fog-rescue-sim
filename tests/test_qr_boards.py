"""Tests for multi-board QR timing manager, HTTP APIs and dynamic planner consumption."""

from __future__ import annotations

from pathlib import Path

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from backend.orchestrator.api import router
from backend.tasks import (
    DEFAULT_BOARD_SLOTS,
    QrBoardManager,
    TaskService,
    validate_boards,
)


def _sample_plan(board_id: int, mode: str, bay: str, wait_s: float = 1.0) -> dict:
    return {
        "board_id": board_id,
        "park_mode": mode,
        "steps": [
            {"action": "wait", "target": "", "duration_s": wait_s},
            {"action": "final_bay", "target": bay, "duration_s": 0.0},
        ],
    }


def test_validate_boards_rejects_bad_configs() -> None:
    with pytest.raises(ValueError):
        validate_boards([])

    # > 4 boards rejected
    too_many = [
        {
            "id": f"b{i}",
            "name": f"B{i}",
            "enabled": True,
            "primary": i == 0,
            "x_m": 0.5,
            "y_m": 0.5,
            "yaw_rad": 0.0,
            "schedule_mode": "fixed",
            "entries": [{"label": "e1", "duration_s": 5.0, "plan": _sample_plan(i, "forward", "4")}],
        }
        for i in range(5)
    ]
    with pytest.raises(ValueError):
        validate_boards(too_many)

    # Out of bounds
    oob = [
        {
            "id": "b0",
            "name": "B0",
            "x_m": 4.5,
            "y_m": 0.5,
            "entries": [{"label": "e1", "duration_s": 5.0, "plan": _sample_plan(1, "forward", "4")}],
        }
    ]
    with pytest.raises(ValueError):
        validate_boards(oob)


def test_qr_board_timeline_round_robin_manual_activate_and_persistence(tmp_path: Path) -> None:
    track = {"parking_bays": [], "side_bays": []}
    ts = TaskService(track, data_dir=tmp_path)
    mgr = QrBoardManager(ts, data_dir=tmp_path)
    assert len(mgr.boards) == 1
    assert mgr.boards[0].id == DEFAULT_BOARD_SLOTS[0]["id"]

    cfg = [
        {
            "id": "qr_bottom",
            "name": "底直道主牌",
            "enabled": True,
            "primary": True,
            "x_m": 0.88,
            "y_m": 0.04,
            "yaw_rad": 0.7854,
            "schedule_mode": "timeline",
            "loop_timeline": True,
            "entries": [
                {"label": "阶段1", "duration_s": 5.0, "plan": _sample_plan(0x11, "forward", "4")},
                {"label": "阶段2", "duration_s": 5.0, "plan": _sample_plan(0x22, "reverse", "2")},
            ],
        },
        {
            "id": "qr_start",
            "name": "出发区副牌",
            "enabled": True,
            "primary": False,
            "x_m": 0.44,
            "y_m": 1.56,
            "yaw_rad": 0.0,
            "schedule_mode": "round_robin",
            "entries": [
                {"label": "轮1", "duration_s": 8.0, "plan": _sample_plan(0x33, "forward", "1")},
                {"label": "轮2", "duration_s": 8.0, "plan": _sample_plan(0x44, "reverse", "3")},
            ],
        },
    ]
    st = mgr.replace_boards(cfg)
    assert len(st["boards"]) == 2
    assert st["boards"][0]["active_plan"]["board_id"] == 0x11
    assert ts.ledger.plan is not None and ts.ledger.plan.board_id == 0x11

    # Timeline advances at t=5.2s
    assert mgr.tick(5.2, 260) is True
    assert mgr.boards[0].active_index == 1
    assert ts.ledger.plan.board_id == 0x22

    # Loop wraps at t=10.5s
    assert mgr.tick(10.5, 525) is True
    assert mgr.boards[0].active_index == 0

    # New round (step back to 0) advances round_robin board qr_start
    assert mgr.tick(0.0, 0) is True
    assert mgr.round_index == 1
    assert mgr.boards[1].active_index == 1

    # Manual activate shifts timeline phase so immediate tick does not snap back
    mgr.activate_entry("qr_bottom", 1)
    assert mgr.boards[0].active_index == 1
    assert mgr.tick(0.2, 10) is False
    assert mgr.boards[0].active_index == 1

    # Reload from disk
    ts2 = TaskService(track, data_dir=tmp_path)
    mgr2 = QrBoardManager(ts2, data_dir=tmp_path)
    assert len(mgr2.boards) == 2
    assert mgr2.boards[1].id == "qr_start"
    assert (tmp_path / "qr_boards.json").is_file()


def test_qr_boards_http_api_and_bidirectional_sync(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    track = {"parking_bays": [], "side_bays": []}
    ts = TaskService(track, data_dir=tmp_path)
    mgr = QrBoardManager(ts, data_dir=tmp_path)
    app = FastAPI()
    app.state.task_service = ts
    app.state.qr_boards = mgr
    app.include_router(router)
    monkeypatch.setenv("FOG_API_TOKEN", "qr-tok")
    headers = {"X-Fog-Token": "qr-tok"}

    with TestClient(app) as client:
        assert client.get("/api/qr/boards").status_code == 401
        r0 = client.get("/api/qr/boards", headers=headers)
        assert r0.status_code == 200
        assert len(r0.json()["boards"]) == 1

        # PUT custom 2-board setup
        payload = {
            "boards": [
                {
                    "id": "qr_bottom",
                    "name": "主牌",
                    "enabled": True,
                    "primary": True,
                    "x_m": 0.88,
                    "y_m": 0.04,
                    "yaw_rad": 0.7854,
                    "schedule_mode": "fixed",
                    "entries": [
                        {"label": "A", "duration_s": 8.0, "plan": _sample_plan(0x55, "forward", "4")},
                        {"label": "B", "duration_s": 8.0, "plan": _sample_plan(0x66, "reverse", "1")},
                    ],
                }
            ]
        }
        r1 = client.put("/api/qr/boards", headers=headers, json=payload)
        assert r1.status_code == 200
        assert r1.json()["boards"][0]["active_plan"]["board_id"] == 0x55

        # Activate entry 1
        r2 = client.post("/api/qr/boards/qr_bottom/activate", headers=headers, json={"entry_index": 1})
        assert r2.status_code == 200
        assert r2.json()["boards"][0]["active_plan"]["board_id"] == 0x66

        # Bidirectional sync from /api/task/preset
        client.post("/api/task/preset", headers=headers, json={"preset": "wait_final_forward"})
        r3 = client.get("/api/qr/boards", headers=headers)
        assert r3.json()["boards"][0]["active_plan"]["board_id"] == 0x21

        # Reset
        r4 = client.post("/api/qr/boards/reset", headers=headers)
        assert r4.status_code == 200
        assert len(r4.json()["boards"]) == 1


def test_planner_accepts_multiple_distinct_qr_boards_in_sequence() -> None:
    from embedded.algo_linux.perception import PerceptionResult
    from embedded.algo_linux.planner import AutonomousMissionPlanner
    from embedded.algo_linux.proto import TelemMsg

    pl = AutonomousMissionPlanner(target_bay="4", vision_v2=True)
    pl.state = "OUTER_LOOP_PRE_FOG"
    telem = TelemMsg(
        tick_ms=0,
        wheel_v_mps=0.3,
        steer_rad=0.0,
        yaw_rate_rad_s=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )
    p1 = PerceptionResult(
        has_frame=True,
        frame_bytes=100,
        tof_min_m=1.2,
        tof_left_m=1.2,
        tof_center_m=1.2,
        tof_right_m=1.2,
        hint_detected=True,
        hint_decoded=True,
        hint_board_id=0x11,
        hint_park_mode="forward",
        hint_steps=[{"action": "final_bay", "target": "2", "duration_s": 0.0}],
    )
    pl.compute(p1, telem, dt_s=0.05)
    assert pl.target_bay == "2" and pl.park_mode == "forward"
    assert len(pl.decoded_boards_log) == 1

    # Second distinct QR board overrides the plan dynamically.
    pl.state = "OUTER_LOOP_POST_FOG"
    p2 = PerceptionResult(
        has_frame=True,
        frame_bytes=100,
        tof_min_m=1.2,
        tof_left_m=1.2,
        tof_center_m=1.2,
        tof_right_m=1.2,
        hint_detected=True,
        hint_decoded=True,
        hint_board_id=0x22,
        hint_park_mode="reverse",
        hint_steps=[
            {"action": "wait", "target": "", "duration_s": 1.0},
            {"action": "final_bay", "target": "1", "duration_s": 0.0},
        ],
    )
    pl.compute(p2, telem, dt_s=0.05)
    assert pl.target_bay == "1" and pl.park_mode == "reverse"
    assert len(pl.decoded_boards_log) == 2
