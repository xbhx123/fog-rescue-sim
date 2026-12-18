"""Focused tests for clean base and video-aligned track topology (track_v1)."""

from __future__ import annotations

from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from backend.bridge.server import app
from backend.core.engine import SimulationEngine
from backend.schema.coords import arena2d_to_yup3d, yup3d_to_arena2d
from backend.schema.models import ManualInput
from backend.track import load_and_build_track

ROOT_DIR = Path(__file__).resolve().parent.parent
TRACK_V1 = ROOT_DIR / "scenes" / "track_v1.json"


def test_redundant_modules_removed() -> None:
    removed = [
        ROOT_DIR / "backend" / "referee",
        ROOT_DIR / "backend" / "vision_sim",
        ROOT_DIR / "backend" / "core" / "sensors.py",
        ROOT_DIR / "backend" / "core" / "world.py",
        ROOT_DIR / "backend" / "bridge" / "udp_loc.py",
        ROOT_DIR / "backend" / "agents" / "baseline_vision.py",
        ROOT_DIR / "backend" / "agents" / "fused_tof_imu.py",
        ROOT_DIR / "scenes" / "21_oval.json",
        ROOT_DIR / "scenes" / "22_fog_lab.json",
        ROOT_DIR / "tests" / "test_sim_project.py",
    ]
    for path in removed:
        assert not path.exists(), f"Redundant path still exists: {path}"


def test_track_v1_geometry_and_constraints() -> None:
    sampled, val = load_and_build_track(TRACK_V1)
    assert val["valid"] is True, val["errors"]
    assert val["errors"] == []
    env = val["outer_envelope_m"]
    assert env["min_x"] >= 0.0
    assert env["max_x"] <= 3.20
    assert env["min_y"] >= 0.0
    assert env["max_y"] <= 2.40
    assert val["min_road_width_m"] > 0.30
    assert val["min_curve_radius_m"] is not None
    assert val["min_curve_radius_m"] >= 0.288
    assert val["bay_count"] == 4
    assert [b["label"] for b in sampled["parking_bays"]] == ["1", "4", "2", "3"]
    for b in sampled["parking_bays"]:
        assert b["width_m"] > 0.22
        assert b["depth_m"] > 0.28


def test_coordinate_round_trip() -> None:
    for xm, ym, hm in [(0.0, 0.0, 0.0), (1.60, 1.20, 0.145), (3.20, 2.40, 0.30)]:
        x3, y3, z3 = arena2d_to_yup3d(xm, ym, hm, arena_height_m=2.40)
        rx, ry, rh = yup3d_to_arena2d(x3, y3, z3, arena_height_m=2.40)
        assert rx == pytest.approx(xm, abs=1e-9)
        assert ry == pytest.approx(ym, abs=1e-9)
        assert rh == pytest.approx(hm, abs=1e-9)


def test_engine_manual_drive_teleport_and_zones() -> None:
    eng = SimulationEngine(TRACK_V1, dt_s=0.02)
    assert eng.last_frame.active_road_id == "outer_loop"
    assert eng.last_frame.in_bounds is True

    eng.set_manual_input(ManualInput(throttle=1.0, steer=0.0))
    for _ in range(20):
        frame = eng.step()
    assert frame.step == 20
    assert frame.v_mps > 0.2
    assert frame.y_m > 1.45

    f_branch = eng.teleport("parking_corridor")
    assert f_branch.active_road_id == "inner_branch"

    # Place vehicle inside bay 1 and verify zone classification
    bay1 = eng.track["parking_bays"][0]
    eng.vehicle.x = bay1["center_x_m"]
    eng.vehicle.y = bay1["center_y_m"]
    f_bay = eng._build_frame()
    assert f_bay.active_road_id == "bay_1"
    assert "停车位 1" in f_bay.current_zone


def test_fastapi_rest_and_websocket() -> None:
    with TestClient(app) as client:
        rh = client.get("/api/health")
        assert rh.status_code == 200
        assert rh.json()["status"] == "ok"
        assert rh.json()["track_id"] == "track_v1"
        assert rh.json()["valid"] is True

        rt = client.get("/api/track")
        assert rt.status_code == 200
        data = rt.json()
        assert data["validation"]["valid"] is True
        assert len(data["track"]["roads"]) == 2
        assert len(data["track"]["parking_bays"]) == 4

        with client.websocket_connect("/ws/sim") as ws:
            init_frame = ws.receive_json()
            assert init_frame["step"] == 0
            ws.send_json({"cmd": "teleport", "spawn_id": "qr_straight"})
            f_tp = ws.receive_json()
            assert f_tp["spawn_id"] == "qr_straight"
            ws.send_json({"cmd": "reset", "spawn_id": "start"})
            f_rst = ws.receive_json()
            assert f_rst["spawn_id"] == "start"
