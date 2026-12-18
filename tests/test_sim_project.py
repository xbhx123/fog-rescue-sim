"""End-to-end test suite for fog-rescue-sim."""

from __future__ import annotations

from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from backend.bridge.server import app
from backend.bridge.udp_loc import parse_udp_pose_payload
from backend.core.engine import SimulationEngine
from backend.referee.scoring import MatchStateMachine21June, Model21HistoricalScorer
from backend.schema.coords import arena2d_to_yup3d, yup3d_to_arena2d

ROOT_DIR = Path(__file__).resolve().parent.parent
SCENE_22 = ROOT_DIR / "scenes" / "22_fog_lab.json"


def test_coordinate_round_trip() -> None:
    for xm, ym, hm in [(0.0, 0.0, 0.0), (1.60, 1.20, 0.145), (3.20, 2.40, 0.30)]:
        x3, y3, z3 = arena2d_to_yup3d(xm, ym, hm, arena_height_m=2.40)
        rx, ry, rh = yup3d_to_arena2d(x3, y3, z3, arena_height_m=2.40)
        assert rx == pytest.approx(xm, abs=1e-9)
        assert ry == pytest.approx(ym, abs=1e-9)
        assert rh == pytest.approx(hm, abs=1e-9)


def test_anti_leakage_and_baseline_vs_fused_closed_loop() -> None:
    # 1. Baseline pure vision collides with cyl_fog_1 in whiteout
    eng_base = SimulationEngine(SCENE_22, agent_id="baseline_vision_only", dt_s=0.02)
    blind_obs_checked = 0
    whiteout_obs_checked = 0
    for _ in range(250):
        frame = eng_base.step()
        obs = eng_base.last_observation
        if obs.visual_confidence < 0.25:
            blind_obs_checked += 1
            assert obs.visual_cross_track_error_m is None
            assert obs.visual_heading_error_rad is None
            assert obs.visual_lookahead_heading_err_rad is None
            dumped = obs.model_dump()
            assert "physical_obstacles" not in dumped
            assert "referee_time_s" not in dumped
        if obs.fog_alpha >= 0.95:
            whiteout_obs_checked += 1
            assert obs.visual_confidence < 0.05
        if frame.ctrl_state == "COLLIDED_STOP":
            break

    assert blind_obs_checked >= 5
    assert whiteout_obs_checked >= 2
    assert eng_base.last_frame.metrics["cylinder_collision_count"] >= 1
    assert eng_base.last_frame.official_score is None

    # 2. Fused Vision + IMU DR + ToF avoids cyl_fog_1, stays in bounds, crosses terrain
    eng_fused = SimulationEngine(SCENE_22, agent_id="fused_vision_tof_imu", dt_s=0.02)
    whiteout_frames = 0
    for _ in range(760):
        frame = eng_fused.step()
        obs = eng_fused.last_observation
        if obs.fog_alpha >= 0.95:
            assert obs.visual_confidence < 0.05
            assert obs.visual_cross_track_error_m is None
            assert "physical_obstacles" not in obs.model_dump()
        if frame.fog_alpha >= 0.95:
            whiteout_frames += 1
            assert frame.referee_time_s - frame.display_time_s == pytest.approx(0.08, abs=1e-3)

    ev_types = [e.event_type for e in eng_fused.last_frame.events]
    assert whiteout_frames >= 30
    assert eng_fused.last_frame.metrics["cylinder_collision_count"] == 0
    assert eng_fused.last_frame.metrics["boundary_touch_count"] == 0
    assert eng_fused.last_frame.metrics["min_cylinder_clearance_m"] > 0.0
    assert eng_fused.last_frame.metrics["terrain_traverse_count"] >= 3
    terrain_kinds = {
        e.detail.get("kind") for e in eng_fused.last_frame.events if e.event_type == "terrain_enter"
    }
    assert {"low_mound", "mesh_patch"} <= terrain_kinds
    assert "cylinder_detected" in ev_types
    assert "visual_recovered" in ev_types
    assert eng_fused.last_frame.official_score is None


def test_21st_historical_scorer_and_june_state_machine() -> None:
    scorer = Model21HistoricalScorer(coin_bonus_s=-5.0)
    scorer.step_time(112.0)
    for _ in range(10):
        scorer.update_collision("ped_1", True)
    scorer.update_collision("ped_1", False)
    scorer.record_wrong_branch()
    for cid in ("c1", "c2", "c3", "c4"):
        assert scorer.collect_coin(cid) is True
    assert scorer.collect_coin("c1") is False

    for gid in ("g1", "g2", "g3", "g4"):
        scorer.pass_hidden_gate(gid)
    assert scorer.pass_arch() is False
    scorer.pass_hidden_gate("g5")
    assert scorer.pass_arch() is True
    assert scorer.net_time_s() == pytest.approx(142.0, abs=1e-6)

    scorer_v3 = Model21HistoricalScorer(coin_bonus_s=-3.0)
    scorer_v3.step_time(112.0)
    scorer_v3.update_collision("ped_1", True)
    scorer_v3.record_wrong_branch()
    for cid in ("c1", "c2", "c3", "c4"):
        scorer_v3.collect_coin(cid)
    assert scorer_v3.net_time_s() == pytest.approx(150.0, abs=1e-6)

    sm = MatchStateMachine21June()
    sm.advance_prep(30.0)
    sm.enter_arena()
    sm.start_run(official=True)
    sm.tick_run(50.0)
    sm.finish_run(valid_finish=False, reason="touch_car")
    sm.complete_reset()
    assert sm.official_attempts_used == 0
    sm.start_run(official=True)
    sm.tick_run(110.0)
    sm.finish_run(valid_finish=True, score_s=142.0)
    sm.complete_reset()
    assert sm.official_attempts_used == 1
    assert sm.valid_scores == [142.0]


def test_udp_localization_parser() -> None:
    pkt = parse_udp_pose_payload(b'{"x": 1.25, "y": 0.62, "yaw": 0.15, "seq": 42, "timestamp": 12.34}')
    assert pkt.x_m == pytest.approx(1.25)
    assert pkt.y_m == pytest.approx(0.62)
    assert pkt.yaw_rad == pytest.approx(0.15)
    assert pkt.seq == 42
    assert pkt.timestamp_s == pytest.approx(12.34)


def test_fastapi_rest_and_websocket() -> None:
    with TestClient(app) as client:
        r_health = client.get("/api/health")
        assert r_health.status_code == 200
        assert r_health.json()["status"] == "ok"

        r_scene = client.get("/api/scene")
        assert r_scene.status_code == 200
        assert r_scene.json()["scene"]["scene_id"] == "22_fog_lab"

        r_agents = client.get("/api/agents")
        assert r_agents.status_code == 200
        agent_ids = {a["agent_id"] for a in r_agents.json()["agents"]}
        assert {"fused_vision_tof_imu", "baseline_vision_only", "manual_keyboard"} <= agent_ids

        with client.websocket_connect("/ws/sim") as ws:
            init_frame = ws.receive_json()
            assert init_frame["step"] == 0
            assert init_frame["official_score"] is None

            ws.send_json({"cmd": "step"})
            next_frame = ws.receive_json()
            assert next_frame["step"] == 1

            ws.send_json({"cmd": "reset"})
            reset_frame = ws.receive_json()
            assert reset_frame["step"] == 0
