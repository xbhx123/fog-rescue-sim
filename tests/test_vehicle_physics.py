"""Quantitative physics tests for 30x30 4-wheel Ackermann + dual rear BLDC model."""

from __future__ import annotations

import math
from pathlib import Path

from fastapi.testclient import TestClient

from backend.bridge.server import app
from backend.core.vehicle import G_MPS2, AckermannVehicle, VehicleParams

ROOT_DIR = Path(__file__).resolve().parent.parent
TRACK_V1 = ROOT_DIR / "scenes" / "track_v1.json"


def test_30x30_envelope_and_derived_specs() -> None:
    p = VehicleParams()
    assert math.isclose(p.length_m, 0.2827, abs_tol=1e-4)
    assert math.isclose(p.width_m, 0.1820, abs_tol=1e-4)
    assert math.isclose(p.height_m, 0.0785, abs_tol=1e-4)
    assert math.isclose(p.wheelbase_m, 0.200, abs_tol=1e-4)
    assert math.isclose(p.track_width_m, 0.155, abs_tol=1e-4)
    assert math.isclose(p.wheel_radius_m, 0.032, abs_tol=1e-4)
    assert math.isclose(p.mass_kg, 0.76, abs_tol=1e-4)
    assert math.isclose(p.gear_ratio, 64.0 / 14.0, abs_tol=1e-4)
    assert p.length_m <= 0.30
    assert p.width_m <= 0.30
    assert p.height_m <= 0.15
    assert p.wheelbase_m + p.front_overhang_m + p.rear_overhang_m <= 0.30 + 1e-9

    specs = p.derived_specs()
    assert specs["footprint_compliant_30x30"] is True
    assert 0.44 < specs["min_turn_radius_m"] < 0.47
    assert 0.25 < specs["max_wheel_torque_nm"] < 0.32
    assert specs["no_load_top_speed_mps"] > p.max_speed_mps
    assert specs["static_front_load_n"] + specs["static_rear_load_n"] == pytest_approx(
        p.mass_kg * G_MPS2, abs=0.05
    )


def pytest_approx(expected: float, abs: float) -> _Approx:
    return _Approx(expected, abs)


class _Approx:
    def __init__(self, expected: float, abs_tol: float) -> None:
        self.expected = expected
        self.abs_tol = abs_tol

    def __eq__(self, other: object) -> bool:
        return isinstance(other, (int, float)) and math.fabs(other - self.expected) <= self.abs_tol


def test_ackermann_front_wheel_geometry_and_clamp() -> None:
    veh = AckermannVehicle(x=0.0, y=0.0, yaw=0.0)
    # Mid-steer left turn: FL is inner (larger angle), FR is outer (smaller angle), horn phi < 0
    mid_delta = math.radians(18.0)
    fl, fr = veh.ackermann_wheel_angles(mid_delta)
    assert fl > mid_delta > fr > 0.0
    assert veh.servo_horn_deg < 0.0

    # Exact stock Boshi C1 full left lock (23.79 deg center -> 28.00 / 21.42 deg, horn -11.435 deg)
    fl_max, fr_max = veh.ackermann_wheel_angles(math.radians(23.79))
    assert math.isclose(math.degrees(fl_max), 28.00, abs_tol=0.15)
    assert math.isclose(math.degrees(fr_max), 21.42, abs_tol=0.15)
    assert math.isclose(veh.servo_horn_deg, -11.435, abs_tol=0.15)

    # Right turn: symmetric opposite signs (FR is inner -> larger magnitude, horn > 0)
    fl_r, fr_r = veh.ackermann_wheel_angles(-mid_delta)
    assert math.isclose(fl_r, -fr, rel_tol=1e-5)
    assert math.isclose(fr_r, -fl, rel_tol=1e-5)
    assert veh.servo_horn_deg > 0.0

    # Hard knuckle angle clamp at stock C1 28.00 deg
    max_inner = math.radians(veh.params.max_inner_wheel_steer_deg)
    fl_big, _ = veh.ackermann_wheel_angles(math.radians(60.0))
    assert math.isclose(fl_big, max_inner, abs_tol=1e-9)

    # Wheel roll angles advance smoothly and wrap cleanly without NaN
    veh_roll = AckermannVehicle(x=0.0, y=0.0, yaw=0.0)
    for _ in range(120):
        veh_roll.step(1.20, 0.0, 0.02)
    rear_mod = 14.0 * 2.0 * math.pi
    front_mod = 2.0 * math.pi
    assert math.isfinite(veh_roll.wheel_angle_rl_rad) and 0.0 <= veh_roll.wheel_angle_rl_rad < rear_mod
    assert math.isfinite(veh_roll.wheel_angle_rr_rad) and 0.0 <= veh_roll.wheel_angle_rr_rad < rear_mod
    assert math.isfinite(veh_roll.wheel_angle_fl_rad) and 0.0 <= veh_roll.wheel_angle_fl_rad < front_mod
    assert math.isfinite(veh_roll.wheel_angle_fr_rad) and 0.0 <= veh_roll.wheel_angle_fr_rad < front_mod
    assert veh_roll.wheel_angle_rl_rad > 1.0 and veh_roll.wheel_angle_fl_rad >= 0.0


def test_standstill_stability_no_drift_or_nan() -> None:
    veh = AckermannVehicle(x=1.0, y=1.2, yaw=0.4)
    for _ in range(100):
        r = veh.step(0.0, math.radians(20.0), 0.02)
        assert math.isfinite(r)
    assert veh.x == 1.0
    assert veh.y == 1.2
    assert math.isclose(veh.yaw, 0.4, abs_tol=1e-9)
    assert veh.vx == 0.0
    assert veh.vy == 0.0
    assert veh.motor_current_l_a == 0.0
    assert veh.motor_current_r_a == 0.0
    assert veh.traction_limited is False


def test_dual_bldc_ediff_current_limit_and_bemf() -> None:
    # Electronic differential on left turn: outer right wheel faster than inner left wheel
    veh_e = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, params=VehicleParams(diff_mode="ackermann_ediff"))
    for _ in range(60):
        veh_e.step(0.60, math.radians(26.0), 0.02)
    assert veh_e.omega_rr > veh_e.omega_rl > 0.0
    assert abs(veh_e.motor_current_l_a) <= veh_e.params.max_motor_current_a + 1e-6
    assert abs(veh_e.motor_current_r_a) <= veh_e.params.max_motor_current_a + 1e-6

    # Locked differential forces equal speed references (tighter wheel-speed delta)
    veh_lk = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, params=VehicleParams(diff_mode="locked"))
    for _ in range(60):
        veh_lk.step(0.60, math.radians(26.0), 0.02)
    assert abs(veh_lk.omega_rr - veh_lk.omega_rl) < abs(veh_e.omega_rr - veh_e.omega_rl)

    # Back-EMF torque rolloff: peak current / accel at low speed >= high speed
    veh_fast = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=0.0)
    veh_fast.step(2.20, 0.0, 0.02)
    i_low = 0.5 * (veh_fast.motor_current_l_a + veh_fast.motor_current_r_a)
    for _ in range(80):
        veh_fast.step(2.20, 0.0, 0.02)
    i_high = 0.5 * (veh_fast.motor_current_l_a + veh_fast.motor_current_r_a)
    assert i_low > 0.0
    assert veh_fast.vx > 1.2
    assert i_high <= veh_fast.params.max_motor_current_a + 1e-6
    # Verify back-EMF limits steady torque below stall torque at speed
    tau_stall = (
        veh_fast.params.gear_ratio
        * veh_fast.params.drivetrain_eff
        * veh_fast.params.motor_kt_nm_per_a
        * veh_fast.params.max_motor_current_a
    )
    assert 0.5 * (veh_fast.motor_torque_l_nm + veh_fast.motor_torque_r_nm) < tau_stall


def test_dynamic_load_transfer() -> None:
    veh = AckermannVehicle(x=0.0, y=0.0, yaw=0.0)
    fz_f0 = veh.wheel_fz_n[0] + veh.wheel_fz_n[1]
    fz_r0 = veh.wheel_fz_n[2] + veh.wheel_fz_n[3]

    # Hard acceleration shifts normal load rearward
    for _ in range(10):
        veh.step(2.0, 0.0, 0.02)
    assert (veh.wheel_fz_n[2] + veh.wheel_fz_n[3]) > fz_r0
    assert (veh.wheel_fz_n[0] + veh.wheel_fz_n[1]) < fz_f0

    # Hard braking shifts normal load forward
    for _ in range(8):
        veh.step(0.0, 0.0, 0.02)
    assert (veh.wheel_fz_n[0] + veh.wheel_fz_n[1]) > fz_f0

    # Left cornering (ay > 0) shifts normal load to right wheels (FR, RR)
    veh_c = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=0.80)
    for _ in range(25):
        veh_c.step(0.80, math.radians(28.0), 0.02)
    assert veh_c.ay > 0.5
    assert (veh_c.wheel_fz_n[1] + veh_c.wheel_fz_n[3]) > (veh_c.wheel_fz_n[0] + veh_c.wheel_fz_n[2])


def test_friction_ellipse_low_vs_high_mu() -> None:
    high_mu = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=1.20)
    low_mu = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=1.20)

    saw_low_limited = False
    max_ay_low = 0.0
    max_ay_high = 0.0
    for _ in range(40):
        high_mu.step(1.20, math.radians(28.0), 0.02, surface_mu=0.85)
        low_mu.step(1.20, math.radians(28.0), 0.02, surface_mu=0.25)
        max_ay_high = max(max_ay_high, abs(high_mu.ay))
        max_ay_low = max(max_ay_low, abs(low_mu.ay))
        if low_mu.traction_limited:
            saw_low_limited = True

    assert saw_low_limited is True
    assert max_ay_low <= 0.32 * G_MPS2
    assert max_ay_high > max_ay_low * 1.4
    # Low-mu RWD cornering breaks rear traction first -> much larger chassis sideslip & lower vx
    assert abs(low_mu.slip_angle_deg) > abs(high_mu.slip_angle_deg) * 2.0
    assert low_mu.vx < high_mu.vx


def test_bumpy_rolling_resistance_and_mound_grade() -> None:
    # Coasting deceleration is stronger on bumpy mat (higher c_rr) than smooth track
    v_smooth = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=0.60, params=VehicleParams(esc_kp=0.0, esc_ki=0.0))
    v_bumpy = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=0.60, params=VehicleParams(esc_kp=0.0, esc_ki=0.0))
    for _ in range(25):
        v_smooth.step(0.0, 0.0, 0.02, surface_mu=0.85, rolling_rr=0.018)
        v_bumpy.step(0.0, 0.0, 0.02, surface_mu=0.58, rolling_rr=0.065)
    assert v_bumpy.vx < v_smooth.vx

    # Uphill grade reduces longitudinal speed compared to flat ground
    v_flat = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=0.40)
    v_hill = AckermannVehicle(x=0.0, y=0.0, yaw=0.0, v=0.40)
    for _ in range(15):
        v_flat.step(0.60, 0.0, 0.02, grade_rad=0.0)
        v_hill.step(0.60, 0.0, 0.02, grade_rad=math.radians(8.0))
    assert v_hill.vx < v_flat.vx


def test_physics_rest_api_round_trip() -> None:
    with TestClient(app) as client:
        r0 = client.get("/api/physics")
        assert r0.status_code == 200
        d0 = r0.json()
        assert d0["derived"]["footprint_compliant_30x30"] is True
        orig_mu = d0["params"]["mu_track"]

        r1 = client.post("/api/physics", json={"mu_track": 0.45, "diff_mode": "locked"})
        assert r1.status_code == 200
        assert math.isclose(r1.json()["params"]["mu_track"], 0.45)
        assert r1.json()["params"]["diff_mode"] == "locked"

        r_bad = client.post("/api/physics", json={"diff_mode": "invalid"})
        assert r_bad.status_code == 400

        # Restore defaults so other tests remain isolated
        r_rst = client.post(
            "/api/physics", json={"mu_track": orig_mu, "diff_mode": "ackermann_ediff"}
        )
        assert r_rst.status_code == 200
