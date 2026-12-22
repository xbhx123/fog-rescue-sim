"""Authoritative competition referee and precision geometry tests."""

from __future__ import annotations

import math
from pathlib import Path

from fastapi.testclient import TestClient

from backend.bridge.server import app
from backend.core.engine import SimulationEngine
from backend.core.vehicle import AckermannVehicle, VehicleParams
from backend.referee import RefereeEngine, bay_heading_metrics, obb_rect_containment
from backend.tasks.models import TaskLedger, TaskPlan, TaskStep
from backend.track import load_and_build_track

TRACK_V1 = Path(__file__).resolve().parent.parent / "scenes" / "track_v1.json"


def _make_rect_obb(cx: float, cy: float, length: float, width: float, yaw: float = 0.0) -> list[tuple[float, float]]:
    hl, hw = 0.5 * length, 0.5 * width
    c, s = math.cos(yaw), math.sin(yaw)
    return [
        (cx + lx * c - ly * s, cy + lx * s + ly * c)
        for lx, ly in [(hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw)]
    ]


def test_obb_rect_containment_and_heading_metrics() -> None:
    bay = (0.91, 1.26, 1.16, 1.57)  # 0.25 x 0.31 m
    # Fully inside
    inside = _make_rect_obb(1.035, 1.415, 0.20, 0.28, 0.0)
    res_in = obb_rect_containment(inside, bay)
    assert res_in["all_corners_inside"] is True
    assert math.isclose(res_in["inside_ratio"], 1.0, abs_tol=1e-6)
    assert math.isclose(res_in["max_protrusion_m"], 0.0, abs_tol=1e-6)

    # Half protruding northward out of y=1.57
    half = _make_rect_obb(1.035, 1.57, 0.20, 0.28, 0.0)
    res_half = obb_rect_containment(half, bay)
    assert res_half["all_corners_inside"] is False
    assert math.isclose(res_half["inside_ratio"], 0.5, abs_tol=1e-3)
    assert math.isclose(res_half["max_protrusion_m"], 0.14, abs_tol=1e-3)

    # Completely outside
    out = _make_rect_obb(2.5, 2.0, 0.20, 0.28, 0.0)
    res_out = obb_rect_containment(out, bay)
    assert res_out["all_corners_inside"] is False
    assert res_out["inside_ratio"] == 0.0

    # Heading metrics (inward = -pi/2)
    h_fwd = bay_heading_metrics(-0.5 * math.pi + math.radians(5.0))
    assert h_fwd["actual_park_mode"] == "forward"
    assert math.isclose(h_fwd["heading_error_deg"], 5.0, abs_tol=0.1)

    h_rev = bay_heading_metrics(0.5 * math.pi - math.radians(8.0))
    assert h_rev["actual_park_mode"] == "reverse"
    assert math.isclose(h_rev["heading_error_deg"], 8.0, abs_tol=0.1)

    h_skew = bay_heading_metrics(0.0)
    assert h_skew["actual_park_mode"] == "skewed"


def test_task_ledger_verifies_park_mode_when_yaw_present() -> None:
    bays = {"4": (0.91, 1.26, 1.16, 1.57)}
    plan_rev = TaskPlan(0x42, "reverse", [TaskStep("final_bay", "4")])
    ledger = TaskLedger(bays, {}, plan=plan_rev)
    t, step = 0.0, 0
    # Heading south (-pi/2) -> forward pose, violates reverse requirement
    for _ in range(110):
        ledger.tick(
            {
                "step": step,
                "time_s": t,
                "x_m": 1.035,
                "y_m": 1.45,
                "v_mps": 0.0,
                "yaw_rad": -0.5 * math.pi,
                "dwell_status": "completed",
            }
        )
        t += 0.02
        step += 1
    assert not ledger.done
    assert any("倒车" in v for v in ledger.violations)

    # Reverse pose (+pi/2) passes
    ledger.reset(plan=plan_rev)
    for _ in range(110):
        ledger.tick(
            {
                "step": step,
                "time_s": t,
                "x_m": 1.035,
                "y_m": 1.45,
                "v_mps": 0.0,
                "yaw_rad": 0.5 * math.pi,
                "dwell_status": "completed",
            }
        )
        t += 0.02
        step += 1
    assert ledger.done
    assert ledger.violations == []


def test_static_post_collision_and_off_road_detection() -> None:
    track, _ = load_and_build_track(TRACK_V1)
    ref = RefereeEngine(track, VehicleParams())
    # Place car directly on the fog gate left stanchion (0.95, 2.05)
    veh_hit = AckermannVehicle(x=0.95, y=2.05, yaw=0.0)
    hit, clr, pid = ref.evaluate_static_posts(veh_hit)
    assert hit is True
    assert clr < 0.0
    assert pid is not None

    # Place car deep inside the blue off-road center area
    veh_off = AckermannVehicle(x=1.20, y=1.00, yaw=0.0)
    w_off, exc, c_off = ref.evaluate_track_keeping(veh_off)
    assert w_off == 4
    assert c_off is True
    assert exc > 0.10


def test_pedestrian_yield_vs_fail_and_teleport_partial_run() -> None:
    eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="manual_keyboard")
    f_tp = eng.teleport("fog_gate")
    rep_tp = eng.referee.report()
    assert rep_tp["partial_run"] is True
    assert f_tp.referee_verdict == "running"

    # Full run crossing pedestrian without yielding triggers PEDESTRIAN_FAIL_YIELD
    eng.reset()
    eng.ped_state = "crossing"
    eng.ped_x = 0.22
    eng.vehicle.x = 0.20
    eng.vehicle.y = 1.15
    eng.vehicle.yaw = 0.5 * math.pi
    eng.vehicle.v = 0.50
    eng.vehicle.vx = 0.50
    eng.step()
    rep = eng.referee.report()
    assert rep["pedestrian"]["status"] in ("failed_yield", "collision")
    assert rep["verdict"] == "failed"


def test_standard_vs_strict_profile_and_shortcut_detection() -> None:
    eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="manual_keyboard")
    eng.reset()
    # Jump straight into sector S4 without visiting S2/S3
    eng.vehicle.x = 2.25
    eng.vehicle.y = 2.20
    eng.vehicle.yaw = 0.0
    eng.step()
    rep_std = eng.referee.report()
    assert any(e["code"] == "SECTOR_SKIPPED" for e in rep_std["events"])
    assert any(i["id"] == "sector_order" and i["status"] == "warn" for i in rep_std["checklist"])

    eng.referee.set_profile("strict")
    rep_str = eng.referee.report()
    assert any(i["id"] == "sector_order" and i["status"] == "fail" for i in rep_str["checklist"])
    assert rep_str["verdict"] == "failed"


def test_demo_autopilot_passes_full_referee_audit() -> None:
    eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="demo_autopilot", target_bay="4")
    for _ in range(3000):
        f = eng.step()
        if f.dwell_status == "completed":
            break
    rep = eng.referee.report()
    assert rep["verdict"] in ("passed", "passed_with_warnings"), rep
    assert rep["sectors_visited"] == 8, rep["sectors"]
    assert rep["pedestrian"]["status"] == "yielded_clean", rep["pedestrian"]
    assert rep["collisions"]["fog_hits"] == 0, rep["collisions"]
    assert rep["collisions"]["post_hits"] == 0, rep["collisions"]
    assert rep["parking"]["bay_correct"] is True, rep["parking"]
    assert rep["parking"]["obb_inside_pct"] >= 90.0, rep["parking"]
    assert rep["parking"]["actual_park_mode"] == "forward", rep["parking"]


def test_referee_rest_api_round_trip(tmp_path: Path) -> None:
    with TestClient(app) as client:
        r0 = client.get("/api/referee/report")
        assert r0.status_code == 200
        d0 = r0.json()
        assert d0["profile"] in ("standard", "strict")
        assert len(d0["checklist"]) == 8
        assert d0["sectors_total"] == 8

        r_bad = client.post("/api/referee/config", json={"profile": "unknown"})
        assert r_bad.status_code == 400

        r_strict = client.post("/api/referee/config", json={"profile": "strict"})
        assert r_strict.status_code == 200
        assert r_strict.json()["profile"] == "strict"

        r_exp = client.post("/api/referee/export")
        assert r_exp.status_code == 200
        exp_path = Path(r_exp.json()["path"])
        assert exp_path.is_file()
        exp_path.unlink(missing_ok=True)

        client.post("/api/referee/config", json={"profile": "standard"})


def test_referee_auto_pause_on_violation_and_task_sync() -> None:
    from backend.tasks import TaskService

    eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="manual_keyboard")
    eng.auto_pause_on_violation = True
    eng.running = True
    eng.ped_state = "crossing"
    eng.ped_x = 0.22
    eng.vehicle.x = 0.20
    eng.vehicle.y = 1.15
    eng.vehicle.yaw = 0.5 * math.pi
    eng.vehicle.v = 0.50
    eng.vehicle.vx = 0.50
    f = eng.step()
    assert eng.running is False
    assert f.running is False
    assert eng.last_auto_pause_reason is not None

    with TestClient(app) as client:
        r_on = client.post("/api/referee/config", json={"auto_pause_on_violation": True})
        assert r_on.status_code == 200
        assert r_on.json()["auto_pause_on_violation"] is True
        r_off = client.post("/api/referee/config", json={"auto_pause_on_violation": False})
        assert r_off.status_code == 200
        assert r_off.json()["auto_pause_on_violation"] is False

    # Verify sync_referee_task marks task_sequence pass immediately after TaskService completes
    eng2 = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="algo_v2_vision", target_bay="4")
    ts = TaskService(eng2.track, "wait_final_forward")
    eng2.set_task_provider(ts.current)
    eng2.reset()
    ts.set_preset("wait_final_forward")
    ts.ledger.step_index = len(ts.ledger.plan.steps)  # type: ignore[union-attr]
    eng2.sync_referee_task(ts.current())
    rep = eng2.referee.report()
    assert any(i["id"] == "task_sequence" and i["status"] == "pass" for i in rep["checklist"])


def test_engine_dwell_resets_when_moving_in_bay() -> None:
    eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="algo_v2_vision", target_bay="4")
    eng.reset()
    # Stopped inside bay -> dwell counts up
    eng.vehicle.v = 0.0
    eng._update_dwell("bay_4", parked_flag=False)
    assert eng.dwell_status == "counting"
    assert eng.dwell_elapsed_s > 0.0

    # Resuming motion inside bay -> dwell must reset so engine never outruns TaskLedger
    eng.vehicle.v = 0.10
    eng._update_dwell("bay_4", parked_flag=False)
    assert eng.dwell_status == "none"
    assert eng.dwell_elapsed_s == 0.0

    # Once completed, moving does not erase completion
    eng.dwell_status = "completed"
    eng.dwell_elapsed_s = eng.DWELL_TARGET_S
    eng._update_dwell("bay_4", parked_flag=False)
    assert eng.dwell_status == "completed"
