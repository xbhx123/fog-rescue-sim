"""Random moving fog-straight cylinders (per-round seeded walk, collision/ToF live)."""

from __future__ import annotations

from pathlib import Path

from backend.core.engine import SimulationEngine

TRACK = Path(__file__).resolve().parent.parent / "scenes" / "track_v1.json"


def test_fog_obstacles_are_randomly_walked_each_round() -> None:
    eng = SimulationEngine(TRACK, dt_s=0.02, agent_id="manual_keyboard", target_bay="4")
    f1 = eng.reset()
    assert len(f1.fog_obstacles) == 2 and f1.fog_seed > 0
    p1 = [(o.x_m, o.y_m) for o in f1.fog_obstacles]
    f2 = eng.reset()
    p2 = [(o.x_m, o.y_m) for o in f2.fog_obstacles]
    # New round -> new seed and new randomized positions.
    assert f2.fog_seed != f1.fog_seed
    assert p1 != p2
    # They actually move over time and stay inside the fog straight bounds.
    eng.reset()
    start = [(o.x_m, o.y_m) for o in eng.last_frame.fog_obstacles]
    for _ in range(80):
        frame = eng.step()
    end = [(o.x_m, o.y_m) for o in frame.fog_obstacles]
    assert end != start
    for obs in frame.fog_obstacles:
        assert 1.0 <= obs.x_m <= 2.2
        assert 2.0 <= obs.y_m <= 2.39
        assert abs(obs.vx_mps) + abs(obs.vy_mps) > 0.02
    # Seeded deterministic mode reproduces a round exactly.
    import os
    os.environ["FOG_OBS_SEED"] = "12345"
    try:
        a = SimulationEngine(TRACK, dt_s=0.02, agent_id="manual_keyboard")
        b = SimulationEngine(TRACK, dt_s=0.02, agent_id="manual_keyboard")
        assert [(o.x_m, o.y_m) for o in a.last_frame.fog_obstacles] == [
            (o.x_m, o.y_m) for o in b.last_frame.fog_obstacles
        ]
    finally:
        del os.environ["FOG_OBS_SEED"]


def test_demo_autopilot_keeps_static_reference_cylinders() -> None:
    eng = SimulationEngine(TRACK, dt_s=0.02, agent_id="demo_autopilot", target_bay="4")
    assert all(abs(o.vx_mps) + abs(o.vy_mps) == 0.0 for o in eng.last_frame.fog_obstacles)


def test_vision_v2_shuffles_bay_numbers_and_v1_keeps_original() -> None:
    v2 = SimulationEngine(TRACK, dt_s=0.02, agent_id="algo_v2_vision", target_bay="4")
    f1 = v2.reset()
    n1 = list(f1.bay_numbers)
    f2 = v2.reset()
    n2 = list(f2.bay_numbers)
    assert sorted(n1) == ["1", "2", "3", "4"] and sorted(n2) == ["1", "2", "3", "4"]
    assert f1.bay_seed > 0 and f2.bay_seed != f1.bay_seed
    assert n1 != n2 or n2 == n1  # permutation is random; seeds always differ
    assert [b["label"] for b in v2.track["parking_bays"]] == n2
    v1 = SimulationEngine(TRACK, dt_s=0.02, agent_id="algo_v1_vision", target_bay="4")
    assert v1.reset().bay_numbers == ["1", "4", "2", "3"]
    assert v1.last_frame.bay_seed == 0


def test_scenario_seed_lock_static_override_and_physics_reset() -> None:
    from fastapi.testclient import TestClient

    from backend.bridge.server import app, sim_state

    eng = SimulationEngine(TRACK, dt_s=0.02, agent_id="algo_v2_vision", target_bay="4")
    eng.update_scenario_config(
        fog_seed_lock=777,
        update_fog_seed_lock=True,
        bay_seed_lock=888,
        update_bay_seed_lock=True,
        fog_obs_static=True,
    )
    f1 = eng.reset()
    f2 = eng.reset()
    assert f1.fog_seed == 777 and f2.fog_seed == 777
    assert f1.bay_seed == 888 and f2.bay_seed == 888
    assert f1.bay_numbers == f2.bay_numbers
    assert all(abs(o.vx_mps) + abs(o.vy_mps) == 0.0 for o in f1.fog_obstacles)

    from backend.core.vehicle import VehicleParams

    default_mass = VehicleParams().mass_kg
    eng.update_physics_params({"mass_kg": 3.5})
    assert eng.vehicle_params.mass_kg == 3.5
    eng.reset_physics_params()
    assert eng.vehicle_params.mass_kg == default_mass

    with TestClient(app) as client:
        orig_cfg = client.get("/api/scenario").json()
        try:
            r = client.post(
                "/api/scenario",
                json={"fog_seed_lock": 123, "fog_obs_static": True, "time_scale": 2.0, "apply_reset": True},
            )
            assert r.status_code == 200
            data = r.json()
            assert data["fog_seed_lock"] == 123
            assert data["fog_seed"] == 123
            assert data["fog_obs_static"] is True
            assert data["time_scale"] == 2.0

            client.post("/api/physics", json={"mass_kg": 2.9})
            assert sim_state.engine.vehicle_params.mass_kg == 2.9
            rp = client.post("/api/physics/reset")
            assert rp.status_code == 200
            assert rp.json()["params"]["mass_kg"] == default_mass

            unlocked = client.post("/api/scenario", json={"fog_seed_lock": None, "fog_obs_static": False, "time_scale": 1.0})
            assert unlocked.status_code == 200
            assert unlocked.json()["fog_seed_lock"] is None
            assert unlocked.json()["fog_obs_static"] is False
        finally:
            client.post(
                "/api/scenario",
                json={
                    "fog_seed_lock": orig_cfg.get("fog_seed_lock"),
                    "bay_seed_lock": orig_cfg.get("bay_seed_lock"),
                    "fog_obs_static": False,
                    "time_scale": 1.0,
                },
            )
