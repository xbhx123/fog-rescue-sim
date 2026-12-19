"""Focused tests for track_v1 topology and video-aligned DemoAutopilotAgent."""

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


def test_track_v1_geometry_and_constraints() -> None:
    sampled, val = load_and_build_track(TRACK_V1)
    assert val["valid"] is True, val["errors"]
    env = val["outer_envelope_m"]
    assert env["min_x"] >= 0.0 and env["max_x"] <= 3.20
    assert env["min_y"] >= 0.0 and env["max_y"] <= 2.40
    assert val["min_road_width_m"] >= 0.30
    assert val["min_curve_radius_m"] is not None and val["min_curve_radius_m"] >= 0.288
    assert val["bay_count"] == 4
    assert val["side_bay_count"] == 2
    assert val["fog_obstacle_count"] == 2
    assert val["bumpy_zone_count"] == 1
    assert val["low_mound_count"] == 3
    assert val["pedestrian_count"] == 1
    assert [b["label"] for b in sampled["parking_bays"]] == ["1", "4", "2", "3"]
    assert [b["label"] for b in sampled["side_bays"]] == ["A", "B"]


def test_coordinate_round_trip() -> None:
    for xm, ym, hm in [(0.0, 0.0, 0.0), (1.60, 1.20, 0.145), (3.20, 2.40, 0.30)]:
        x3, y3, z3 = arena2d_to_yup3d(xm, ym, hm, arena_height_m=2.40)
        rx, ry, rh = yup3d_to_arena2d(x3, y3, z3, arena_height_m=2.40)
        assert rx == pytest.approx(xm, abs=1e-9)
        assert ry == pytest.approx(ym, abs=1e-9)
        assert rh == pytest.approx(hm, abs=1e-9)


def test_demo_autopilot_full_sequence_and_parking() -> None:
    for bay in ("1", "4", "2", "3"):
        eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="demo_autopilot", target_bay=bay)
        max_fog = 0.0
        min_tof = 9.99
        saw_counting = False
        saw_bumpy = False
        saw_mound = False
        saw_ped_yield = False
        visited_roads: set[str] = set()
        for _ in range(3000):
            f = eng.step()
            assert f.in_bounds is True, f"Bay {bay} went out of bounds at step {f.step}"
            assert f.obstacle_hit is False, (
                f"Bay {bay} hit fog obstacle at step {f.step} ({f.x_m}, {f.y_m}) "
                f"clr={f.min_obstacle_clearance_m}"
            )
            assert f.pedestrian_hit is False, (
                f"Bay {bay} hit pedestrian at step {f.step} car=({f.x_m},{f.y_m}) ped=({f.pedestrian_x_m},{f.pedestrian_y_m})"
            )
            max_fog = max(max_fog, f.fog_alpha)
            min_tof = min(min_tof, f.tof_min_range_m)
            visited_roads.add(f.active_road_id)
            if f.on_bumpy_road:
                saw_bumpy = True
            if f.on_low_mound:
                saw_mound = True
            if f.pedestrian_yielded:
                saw_ped_yield = True
            if f.dwell_status == "counting":
                saw_counting = True
            if f.dwell_status == "completed":
                break

        last = eng.last_frame
        assert max_fog >= 0.90
        assert min_tof < 0.80
        assert saw_ped_yield is True
        assert saw_mound is True
        assert saw_bumpy is True
        assert {"outer_loop", "inner_loop_u", f"bay_{bay}"} <= visited_roads
        assert saw_counting is True
        assert last.dwell_status == "completed"
        assert last.dwell_remaining_s == 0.0
        assert last.active_road_id == f"bay_{bay}"
        assert abs(last.v_mps) < 0.02


def test_manual_drive_and_teleport() -> None:
    eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="manual_keyboard")
    eng.set_manual_input(ManualInput(throttle=1.0, steer=0.0))
    for _ in range(20):
        frame = eng.step()
    assert frame.step == 20
    assert frame.v_mps > 0.2

    f_bay4 = eng.teleport("parked_bay_4")
    assert f_bay4.active_road_id == "bay_4"
    assert "停车位 4" in f_bay4.current_zone


def test_fastapi_rest_and_websocket() -> None:
    with TestClient(app) as client:
        rh = client.get("/api/health")
        assert rh.status_code == 200
        assert rh.json()["status"] == "ok"
        assert rh.json()["agent_id"] == "demo_autopilot"

        ra = client.get("/api/agents")
        assert ra.status_code == 200
        ids = {a["agent_id"] for a in ra.json()["agents"]}
        assert {"demo_autopilot", "manual_keyboard"} <= ids

        rt = client.get("/api/track")
        assert rt.status_code == 200
        assert len(rt.json()["demo_route"]) > 200

        with client.websocket_connect("/ws/sim") as ws:
            init_frame = ws.receive_json()
            assert init_frame["agent_id"] == "demo_autopilot"

            ws.send_json({"cmd": "set_target_bay", "target_bay": "2"})
            f_bay2 = ws.receive_json()
            assert f_bay2["target_bay"] == "2"

            ws.send_json({"cmd": "select_agent", "agent_id": "manual_keyboard"})
            f_man = ws.receive_json()
            assert f_man["agent_id"] == "manual_keyboard"

            ws.send_json({"cmd": "select_agent", "agent_id": "demo_autopilot"})
            f_demo = ws.receive_json()
            assert f_demo["agent_id"] == "demo_autopilot"
