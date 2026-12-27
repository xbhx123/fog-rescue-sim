"""4-wheel BoshiweiLong C1 Ackermann + dual RS-380 motor + dynamic load transfer + Pacejka model.

Geometry, 3D pendulum-horn steering linkage, 64T:14T drivetrain, and mass properties
match the reconstructed official BoshiweiLong C1 CAD model (282.7 x 182.0 x 78.5 mm).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from backend.schema.coords import wrap_angle

G_MPS2 = 9.81
AIR_DENSITY = 1.225

# Exact BoshiweiLong C1 CAD steering linkage constants (mm, radians) from params_c1.py
C1_WHEELBASE_MM = 200.0
C1_HALF_TRACK_MM = 77.5
C1_X_KINGPIN_MM = 100.0
C1_Y_KINGPIN_MM = 63.5
C1_X_HORN_MM = 103.5
C1_Z_SERVO_SHAFT_MM = 51.8
C1_HORN_R_MM = 26.8
C1_SAVER_DY_MM = 8.0
C1_ARM_X_MM = 11.0
C1_ARM_Y_MM = 7.164
C1_Z_TIE_MM = 25.0
C1_PHI_MAX_RAD = math.radians(11.435)
C1_MAX_INNER_DEG = 28.00
C1_MAX_CENTER_STEER_DEG = math.degrees(
    math.atan(C1_WHEELBASE_MM / (C1_HALF_TRACK_MM + C1_WHEELBASE_MM / math.tan(math.radians(C1_MAX_INNER_DEG))))
)
C1_TIE_ROD_LEN_MM = math.sqrt(
    ((C1_X_KINGPIN_MM - C1_ARM_X_MM) - C1_X_HORN_MM) ** 2
    + ((C1_Y_KINGPIN_MM - C1_ARM_Y_MM) - C1_SAVER_DY_MM) ** 2
    + (C1_Z_TIE_MM - (C1_Z_SERVO_SHAFT_MM - C1_HORN_R_MM)) ** 2
)


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _c1_horn_ball_world(side: int, phi: float) -> tuple[float, float, float]:
    c, s = math.cos(phi), math.sin(phi)
    py = (side * C1_SAVER_DY_MM) * c + C1_HORN_R_MM * s
    pz = C1_Z_SERVO_SHAFT_MM + (side * C1_SAVER_DY_MM) * s - C1_HORN_R_MM * c
    return (C1_X_HORN_MM, py, pz)


def _c1_arm_ball_world(side: int, theta: float) -> tuple[float, float, float]:
    ct, st = math.cos(theta), math.sin(theta)
    vx, vy = -C1_ARM_X_MM, -side * C1_ARM_Y_MM
    bx = C1_X_KINGPIN_MM + vx * ct - vy * st
    by = side * C1_Y_KINGPIN_MM + vx * st + vy * ct
    return (bx, by, C1_Z_TIE_MM)


def _c1_tie_residual(side: int, theta: float, phi: float) -> float:
    px, py, pz = _c1_horn_ball_world(side, phi)
    bx, by, bz = _c1_arm_ball_world(side, theta)
    return math.sqrt((bx - px) ** 2 + (by - py) ** 2 + (bz - pz) ** 2) - C1_TIE_ROD_LEN_MM


def _c1_solve_theta(side: int, phi: float) -> float:
    """Solve knuckle yaw angle theta for horn roll phi along the physical branch."""
    theta = 0.0
    h = 1e-5
    steps = 8
    for k in range(1, steps + 1):
        p = phi * k / steps
        for _ in range(12):
            f = _c1_tie_residual(side, theta, p)
            if abs(f) < 1e-10:
                break
            d = (_c1_tie_residual(side, theta + h, p) - f) / h
            if abs(d) < 1e-7:
                break
            theta += _clamp(-f / d, -0.08, 0.08)
    return theta


def c1_solve_linkage_from_center(center_steer: float) -> tuple[float, float, float]:
    """Solve exact Boshi C1 3D linkage (steer_fl_rad, steer_fr_rad, horn_phi_rad).

    Positive center_steer turns LEFT (CCW): FL is inner (> FR > 0) and horn phi < 0.
    """
    if abs(center_steer) < 1e-7:
        return 0.0, 0.0, 0.0
    sign = 1.0 if center_steer >= 0.0 else -1.0
    max_inner = math.radians(C1_MAX_INNER_DEG)
    t = math.tan(_clamp(abs(center_steer), 0.0, math.radians(60.0)))
    denom = 1.0 - (C1_HALF_TRACK_MM / C1_WHEELBASE_MM) * t
    theta_in = max_inner if denom <= 0.05 else _clamp(math.atan(t / denom), 0.0, max_inner)

    # Continuation from (theta=0, phi=0) along the physical branch (phi <= 0)
    phi = 0.0
    h = 1e-5
    steps = 8
    for k in range(1, steps + 1):
        th = theta_in * k / steps
        for _ in range(12):
            f = _c1_tie_residual(+1, th, phi)
            if abs(f) < 1e-10:
                break
            d = (_c1_tie_residual(+1, th, phi + h) - f) / h
            if abs(d) < 1e-7:
                break
            phi = _clamp(phi + _clamp(-f / d, -0.05, 0.05), -C1_PHI_MAX_RAD, 0.0)

    theta_in_actual = _c1_solve_theta(+1, phi)
    theta_out = _c1_solve_theta(-1, phi)
    if sign > 0.0:
        return theta_in_actual, theta_out, phi
    return -theta_out, -theta_in_actual, -phi


@dataclass
class VehicleParams:
    # --- BoshiweiLong C1 official CAD geometry (282.7 x 182.0 x 78.5 mm) ---
    length_m: float = 0.2827
    width_m: float = 0.1820
    height_m: float = 0.0785
    wheelbase_m: float = 0.200          # L
    track_width_m: float = 0.155        # T (center-to-center; 0.182 m outer with 27 mm tires)
    front_overhang_m: float = 0.0507
    rear_overhang_m: float = 0.0320
    wheel_radius_m: float = 0.032       # r_w (64 mm dia tire)
    cg_from_rear_m: float = 0.090       # l_r (CG_X = -0.010 m from chassis center)
    cg_height_m: float = 0.038          # h_cg

    # --- Mass & inertia (from dynamics_c1.py) ---
    mass_kg: float = 0.76
    yaw_inertia_kgm2: float = 0.0058    # I_z
    wheel_inertia_kgm2: float = 5.0e-5  # I_w (wheel + reflected rotor inertia)
    front_roll_stiffness_ratio: float = 0.35

    # --- Stock Boshi C1 S-U400 servo & 3D pendulum-horn Ackermann limits ---
    max_steer_deg: float = 23.79        # equiv. bicycle center steer -> R_min = 0.4536 m
    max_inner_wheel_steer_deg: float = 28.00
    max_steer_rate_deg_s: float = 441.0 # S-U400: 0.13 s / 60 deg (~7.7 rad/s)
    steer_tau_s: float = 0.028

    # --- Dual RS-380 brushed powertrain (7.2 V, 64T:14T external gears = 4.5714:1) ---
    battery_v: float = 7.2
    gear_ratio: float = 64.0 / 14.0
    drivetrain_eff: float = 0.90
    motor_kt_nm_per_a: float = 0.004584
    motor_r_ohm: float = 0.48
    max_motor_current_a: float = 15.0
    motor_viscous_nm_s: float = 1.0e-4
    max_speed_mps: float = 2.20
    max_reverse_mps: float = 0.80
    esc_kp: float = 0.055
    esc_ki: float = 0.16
    diff_mode: str = "ackermann_ediff"  # "ackermann_ediff" | "locked" | "open"

    # --- Tire Pacejka & surface friction / rolling resistance ---
    mu_track: float = 0.90              # Boshi C1 rubber tire on indoor PVC track
    mu_offroad: float = 0.72            # blue arena mat
    mu_bumpy: float = 0.58              # waffle bumpy mat
    mu_mound: float = 0.78              # low dome mound
    c_rr_track: float = 0.018
    c_rr_offroad: float = 0.028
    c_rr_bumpy: float = 0.065
    c_rr_mound: float = 0.030
    tire_b_lat: float = 7.5
    tire_c_lat: float = 1.35
    tire_b_lon: float = 10.0
    tire_c_lon: float = 1.50
    aero_cda: float = 0.014
    physics_substeps: int = 6           # 300 Hz internal integration per 50 Hz engine step

    def derived_specs(self) -> dict[str, Any]:
        """Compute key engineering metrics derived from current vehicle parameters."""
        l_r = _clamp(self.cg_from_rear_m, 0.02, self.wheelbase_m - 0.02)
        l_f = self.wheelbase_m - l_r
        weight = self.mass_kg * G_MPS2
        static_front = weight * (l_r / self.wheelbase_m)
        static_rear = weight * (l_f / self.wheelbase_m)
        max_steer_rad = math.radians(max(1.0, self.max_steer_deg))
        min_turn_radius = self.wheelbase_m / math.tan(max_steer_rad)
        max_wheel_torque = (
            self.gear_ratio * self.drivetrain_eff * self.motor_kt_nm_per_a * self.max_motor_current_a
        )
        max_drive_force = 2.0 * max_wheel_torque / max(1e-4, self.wheel_radius_m)
        no_load_omega_w = self.battery_v / max(1e-6, self.motor_kt_nm_per_a * self.gear_ratio)
        no_load_top_speed = no_load_omega_w * self.wheel_radius_m
        return {
            "min_turn_radius_m": round(min_turn_radius, 4),
            "max_wheel_torque_nm": round(max_wheel_torque, 4),
            "max_drive_force_n": round(max_drive_force, 3),
            "no_load_top_speed_mps": round(no_load_top_speed, 3),
            "static_front_load_n": round(static_front, 3),
            "static_rear_load_n": round(static_rear, 3),
            "max_lateral_accel_mps2": round(self.mu_track * G_MPS2, 3),
            "footprint_compliant_30x30": bool(
                self.length_m <= 0.3001 and self.width_m <= 0.3001 and self.height_m <= 0.1501
            ),
        }


@dataclass
class AckermannVehicle:
    """Dynamic 4-wheel Ackermann vehicle referenced at rear axle midpoint (x, y, yaw)."""

    x: float
    y: float
    yaw: float
    v: float = 0.0
    steer: float = 0.0
    params: VehicleParams = field(default_factory=VehicleParams)

    # Dynamic rigid-body & actuator states
    vx: float = 0.0
    vy: float = 0.0
    yaw_rate: float = 0.0
    ax: float = 0.0
    ay: float = 0.0
    steer_fl: float = 0.0
    steer_fr: float = 0.0
    omega_rl: float = 0.0
    omega_rr: float = 0.0
    esc_int_l: float = 0.0
    esc_int_r: float = 0.0
    motor_current_l_a: float = 0.0
    motor_current_r_a: float = 0.0
    motor_torque_l_nm: float = 0.0
    motor_torque_r_nm: float = 0.0
    wheel_slip_l: float = 0.0
    wheel_slip_r: float = 0.0
    wheel_fz_n: tuple[float, float, float, float] = (4.30, 4.30, 4.77, 4.77)
    surface_mu: float = 0.85
    friction_usage_pct: float = 0.0
    traction_limited: bool = False
    slip_angle_deg: float = 0.0
    body_pitch_dyn_deg: float = 0.0
    body_roll_dyn_deg: float = 0.0
    wheel_speed_mps: float = 0.0
    servo_horn_deg: float = 0.0
    wheel_angle_fl_rad: float = 0.0
    wheel_angle_fr_rad: float = 0.0
    wheel_angle_rl_rad: float = 0.0
    wheel_angle_rr_rad: float = 0.0

    def __post_init__(self) -> None:
        r_w = max(1e-4, self.params.wheel_radius_m)
        self.vx = self.v
        self.omega_rl = self.v / r_w
        self.omega_rr = self.v / r_w
        self.wheel_speed_mps = self.v
        self.steer_fl, self.steer_fr = self.ackermann_wheel_angles(self.steer)
        self.surface_mu = self.params.mu_track
        l_r = _clamp(self.params.cg_from_rear_m, 0.02, self.params.wheelbase_m - 0.02)
        l_f = self.params.wheelbase_m - l_r
        w_n = self.params.mass_kg * G_MPS2
        fzf_h = 0.5 * w_n * (l_r / self.params.wheelbase_m)
        fzr_h = 0.5 * w_n * (l_f / self.params.wheelbase_m)
        self.wheel_fz_n = (fzf_h, fzf_h, fzr_h, fzr_h)

    def ackermann_wheel_angles(self, center_steer: float) -> tuple[float, float]:
        """Compute front wheel angles (FL, FR) in radians and update servo_horn_deg."""
        p = self.params
        if abs(center_steer) < 1e-6:
            self.servo_horn_deg = 0.0
            return 0.0, 0.0
        # Use exact reconstructed Boshi C1 3D pendulum-horn linkage under stock C1 geometry
        if (
            abs(p.wheelbase_m - 0.200) < 1e-4
            and abs(p.track_width_m - 0.155) < 1e-4
            and abs(p.max_inner_wheel_steer_deg - C1_MAX_INNER_DEG) < 0.15
            and abs(center_steer) <= math.radians(23.80)
        ):
            d_fl, d_fr, phi = c1_solve_linkage_from_center(center_steer)
            self.servo_horn_deg = math.degrees(phi)
            return d_fl, d_fr
        max_inner = math.radians(p.max_inner_wheel_steer_deg)
        t = math.tan(_clamp(center_steer, -math.radians(80.0), math.radians(80.0)))
        half_t_over_l = (0.5 * p.track_width_m) / max(1e-4, p.wheelbase_m)
        denom_fl = 1.0 - half_t_over_l * t
        denom_fr = 1.0 + half_t_over_l * t
        d_fl = math.copysign(max_inner, t) if denom_fl <= 0.05 else math.atan(t / denom_fl)
        d_fr = math.copysign(max_inner, t) if denom_fr <= 0.05 else math.atan(t / denom_fr)
        max_s = max(1e-4, math.radians(p.max_steer_deg))
        self.servo_horn_deg = _clamp(
            -(center_steer / max_s) * math.degrees(C1_PHI_MAX_RAD),
            -15.0,
            15.0,
        )
        return _clamp(d_fl, -max_inner, max_inner), _clamp(d_fr, -max_inner, max_inner)

    def step(
        self,
        target_v: float,
        target_steer: float,
        dt: float,
        *,
        surface_mu: float | None = None,
        rolling_rr: float | None = None,
        grade_rad: float = 0.0,
    ) -> float:
        """Advance 4-wheel dynamic Ackermann + dual rear BLDC model by dt seconds."""
        p = self.params
        mu = p.mu_track if surface_mu is None else max(0.05, float(surface_mu))
        c_rr = p.c_rr_track if rolling_rr is None else max(0.0, float(rolling_rr))
        self.surface_mu = mu

        if dt <= 0.0:
            return self.yaw_rate

        max_steer = math.radians(p.max_steer_deg)
        clamped_steer = _clamp(target_steer, -max_steer, max_steer)
        clamped_v = _clamp(target_v, -p.max_reverse_mps, p.max_speed_mps)

        n_sub = max(1, int(p.physics_substeps))
        h = dt / n_sub
        l_w = max(1e-4, p.wheelbase_m)
        t_w = max(1e-4, p.track_width_m)
        l_r = _clamp(p.cg_from_rear_m, 0.02, l_w - 0.02)
        l_f = l_w - l_r
        r_w = max(1e-4, p.wheel_radius_m)
        m = max(0.1, p.mass_kg)
        i_z = max(1e-4, p.yaw_inertia_kgm2)
        i_w = max(1e-6, p.wheel_inertia_kgm2)
        max_dsteer_rate = math.radians(p.max_steer_rate_deg_s)
        g_sin = math.sin(grade_rad)
        g_cos = math.cos(grade_rad)

        wheel_positions = (
            (l_f, 0.5 * t_w),   # FL
            (l_f, -0.5 * t_w),  # FR
            (-l_r, 0.5 * t_w),  # RL
            (-l_r, -0.5 * t_w), # RR
        )

        # Track worst-case traction usage across substeps
        max_usage = 0.0
        any_limited = False

        for _ in range(n_sub):
            # 1. Steering servo: first-order lag + rate limit
            steer_rate_cmd = (clamped_steer - self.steer) / max(p.steer_tau_s, h)
            dsteer = _clamp(steer_rate_cmd, -max_dsteer_rate, max_dsteer_rate) * h
            self.steer = _clamp(self.steer + dsteer, -max_steer, max_steer)
            self.steer_fl, self.steer_fr = self.ackermann_wheel_angles(self.steer)

            # 2. Clean standstill hold (prevents tire creep/jitter at zero speed)
            if (
                abs(clamped_v) < 1e-3
                and abs(self.vx) < 0.015
                and abs(self.vy) < 0.015
                and abs(self.omega_rl) < 0.5
                and abs(self.omega_rr) < 0.5
            ):
                self.vx = 0.0
                self.vy = 0.0
                self.yaw_rate = 0.0
                self.ax = 0.0
                self.ay = 0.0
                self.omega_rl = 0.0
                self.omega_rr = 0.0
                self.esc_int_l = 0.0
                self.esc_int_r = 0.0
                self.motor_current_l_a = 0.0
                self.motor_current_r_a = 0.0
                self.motor_torque_l_nm = 0.0
                self.motor_torque_r_nm = 0.0
                self.wheel_slip_l = 0.0
                self.wheel_slip_r = 0.0
                static_f = 0.5 * m * G_MPS2 * g_cos * (l_r / l_w)
                static_r = 0.5 * m * G_MPS2 * g_cos * (l_f / l_w)
                self.wheel_fz_n = (static_f, static_f, static_r, static_r)
                continue

            # 3. Dual rear BLDC electronic differential target wheel speeds
            if p.diff_mode == "ackermann_ediff":
                diff_factor = (0.5 * t_w / l_w) * math.tan(self.steer)
                v_rl_ref = clamped_v * (1.0 - diff_factor)
                v_rr_ref = clamped_v * (1.0 + diff_factor)
            else:
                v_rl_ref = clamped_v
                v_rr_ref = clamped_v

            omega_rl_ref = v_rl_ref / r_w
            omega_rr_ref = v_rr_ref / r_w

            # 4. Per-motor ESC PI + back-EMF feedforward + current limit
            inv_vbat = 1.0 / max(1.0, p.battery_v)
            bemf_gain = p.motor_kt_nm_per_a * p.gear_ratio
            if p.diff_mode == "open":
                omega_avg_ref = clamped_v / r_w
                omega_avg = 0.5 * (self.omega_rl + self.omega_rr)
                err_avg = omega_avg_ref - omega_avg
                if abs(omega_avg_ref) < 1e-3:
                    self.esc_int_l *= 0.85
                else:
                    self.esc_int_l = _clamp(self.esc_int_l + err_avg * h, -1.0, 1.0)
                self.esc_int_r = self.esc_int_l
                ff_avg = bemf_gain * omega_avg_ref * inv_vbat
                u_l = _clamp(ff_avg + p.esc_kp * err_avg + p.esc_ki * self.esc_int_l, -1.0, 1.0)
                u_r = u_l
            else:
                err_l = omega_rl_ref - self.omega_rl
                err_r = omega_rr_ref - self.omega_rr
                if abs(omega_rl_ref) < 1e-3:
                    self.esc_int_l *= 0.85
                else:
                    self.esc_int_l = _clamp(self.esc_int_l + err_l * h, -1.0, 1.0)
                if abs(omega_rr_ref) < 1e-3:
                    self.esc_int_r *= 0.85
                else:
                    self.esc_int_r = _clamp(self.esc_int_r + err_r * h, -1.0, 1.0)
                ff_l = bemf_gain * omega_rl_ref * inv_vbat
                ff_r = bemf_gain * omega_rr_ref * inv_vbat
                u_l = _clamp(ff_l + p.esc_kp * err_l + p.esc_ki * self.esc_int_l, -1.0, 1.0)
                u_r = _clamp(ff_r + p.esc_kp * err_r + p.esc_ki * self.esc_int_r, -1.0, 1.0)

            bemf_l = bemf_gain * self.omega_rl
            bemf_r = bemf_gain * self.omega_rr
            r_ohm = max(0.05, p.motor_r_ohm)
            i_l = _clamp((u_l * p.battery_v - bemf_l) / r_ohm, -p.max_motor_current_a, p.max_motor_current_a)
            i_r = _clamp((u_r * p.battery_v - bemf_r) / r_ohm, -p.max_motor_current_a, p.max_motor_current_a)

            tau_l = p.gear_ratio * p.drivetrain_eff * p.motor_kt_nm_per_a * i_l - p.motor_viscous_nm_s * self.omega_rl
            tau_r = p.gear_ratio * p.drivetrain_eff * p.motor_kt_nm_per_a * i_r - p.motor_viscous_nm_s * self.omega_rr
            self.motor_current_l_a = i_l
            self.motor_current_r_a = i_r
            self.motor_torque_l_nm = tau_l
            self.motor_torque_r_nm = tau_r

            # 5. Dynamic normal load transfer across all 4 wheels
            weight_norm = m * G_MPS2 * g_cos
            dfz_lon = m * (self.ax + G_MPS2 * g_sin) * p.cg_height_m / l_w
            fz_front = weight_norm * (l_r / l_w) - dfz_lon
            fz_rear = weight_norm * (l_f / l_w) + dfz_lon

            dfz_lat_tot = m * self.ay * p.cg_height_m / t_w
            r_roll = _clamp(p.front_roll_stiffness_ratio, 0.1, 0.9)
            dfz_lat_f = dfz_lat_tot * r_roll
            dfz_lat_r = dfz_lat_tot * (1.0 - r_roll)

            fz_min = 0.05 * (m * G_MPS2 * 0.25)
            fz_fl = max(fz_min, 0.5 * fz_front - dfz_lat_f)
            fz_fr = max(fz_min, 0.5 * fz_front + dfz_lat_f)
            fz_rl = max(fz_min, 0.5 * fz_rear - dfz_lat_r)
            fz_rr = max(fz_min, 0.5 * fz_rear + dfz_lat_r)
            self.wheel_fz_n = (fz_fl, fz_fr, fz_rl, fz_rr)

            # 6. 4-wheel combined-slip Pacejka tire forces + Kamm friction circle
            steers = (self.steer_fl, self.steer_fr, 0.0, 0.0)
            fzs = (fz_fl, fz_fr, fz_rl, fz_rr)
            speed_mag = math.hypot(self.vx, self.vy)
            slip_atten = min(1.0, speed_mag / 0.05)

            sum_fx = 0.0
            sum_fy = 0.0
            sum_mz = 0.0
            d_fy_dvy_sum = 0.0
            d_mz_dr_sum = 0.0
            d_fx_dvx_sum = 0.0
            # Track per-wheel tire drive force & linearized rotational stiffness for stable implicit update
            fx_drive_rear = [0.0, 0.0]
            kappa_rear = [0.0, 0.0]
            denom_k_rear = [0.18, 0.18]
            f_lim_rear = [0.0, 0.0]
            sat_rear = [1.0, 1.0]
            v_wx_front = [0.0, 0.0]

            for idx in range(4):
                xi, yi = wheel_positions[idx]
                delta = steers[idx]
                fz = fzs[idx]

                # Local wheel-hub velocity in body frame
                v_hx = self.vx - self.yaw_rate * yi
                v_hy = self.vy + self.yaw_rate * xi

                cd, sd = math.cos(delta), math.sin(delta)
                v_wx = v_hx * cd + v_hy * sd
                v_wy = -v_hx * sd + v_hy * cd
                if idx < 2:
                    v_wx_front[idx] = v_wx

                # Lateral slip angle (smoothly regularized at low speed)
                v_reg = max(abs(v_wx), 0.18)
                alpha = -math.atan2(v_wy, v_reg) * slip_atten
                fy0 = mu * fz * math.sin(p.tire_c_lat * math.atan(p.tire_b_lat * alpha))

                # Longitudinal force & rolling resistance
                f_rr = c_rr * fz * math.tanh(v_wx / 0.05)
                if idx >= 2:
                    omega_w = self.omega_rl if idx == 2 else self.omega_rr
                    v_rim = omega_w * r_w
                    denom_k = max(abs(v_wx), abs(v_rim), 0.18)
                    denom_k_rear[idx - 2] = denom_k
                    f_lim_rear[idx - 2] = mu * fz
                    kappa = _clamp((v_rim - v_wx) / denom_k, -1.5, 1.5)
                    kappa_rear[idx - 2] = kappa
                    fx_tire = mu * fz * math.sin(p.tire_c_lon * math.atan(p.tire_b_lon * kappa))
                    fx0 = fx_tire - f_rr
                else:
                    fx_tire = 0.0
                    fx0 = -f_rr

                # Kamm friction circle saturation
                f_lim = mu * fz
                f_mag = math.hypot(fx0, fy0)
                usage = f_mag / max(1e-6, f_lim)
                if usage > max_usage:
                    max_usage = usage
                if f_mag > 0.98 * f_lim:
                    any_limited = True
                if f_mag > f_lim and f_mag > 1e-9:
                    scale = f_lim / f_mag
                    fx = fx0 * scale
                    fy = fy0 * scale
                    fx_tire_eff = fx_tire * scale
                else:
                    scale = 1.0
                    fx = fx0
                    fy = fy0
                    fx_tire_eff = fx_tire

                if idx >= 2:
                    fx_drive_rear[idx - 2] = fx_tire_eff
                    sat_rear[idx - 2] = scale
                    # Linearized longitudinal tire slope d(Fx)/d(vx) for implicit stability
                    bk_x = p.tire_b_lon * abs(kappa_rear[idx - 2])
                    slp_x = (p.tire_c_lon * p.tire_b_lon / (1.0 + bk_x * bk_x)) * math.cos(
                        p.tire_c_lon * math.atan(bk_x)
                    )
                    d_fx_dvx_sum += max(0.0, f_lim * scale * slp_x / denom_k_rear[idx - 2])

                # Linearized lateral tire cornering stiffness C_alpha for implicit (vy, yaw_rate) stability
                ba_y = p.tire_b_lat * abs(alpha)
                slp_y = (p.tire_c_lat * p.tire_b_lat / (1.0 + ba_y * ba_y)) * math.cos(
                    p.tire_c_lat * math.atan(ba_y)
                )
                c_alpha = max(0.0, f_lim * scale * slp_y * slip_atten / v_reg)
                d_fy_dvy_sum += c_alpha * (cd * cd)
                d_mz_dr_sum += c_alpha * (xi * xi * cd * cd + yi * yi * sd * sd)

                # Rotate wheel-frame forces back to body frame
                fbx = fx * cd - fy * sd
                fby = fx * sd + fy * cd
                sum_fx += fbx
                sum_fy += fby
                sum_mz += xi * fby - yi * fbx

            self.wheel_slip_l = kappa_rear[0]
            self.wheel_slip_r = kappa_rear[1]

            # Implicit (Backward-Euler linearized) rear wheel rotational dynamics:
            # includes back-EMF + active ESC proportional feedback + linearized Pacejka slope
            # so wheel speed is unconditionally stable at any speed (zero limit-cycle ringing).
            d_bemf_d_omega = (
                p.gear_ratio
                * p.drivetrain_eff
                * p.motor_kt_nm_per_a
                * (bemf_gain + p.esc_kp * p.battery_v)
                / r_ohm
                + p.motor_viscous_nm_s
            )
            max_omega = (p.max_speed_mps * 1.45) / r_w
            min_omega = -(p.max_reverse_mps * 1.45) / r_w
            for side in (0, 1):
                tau_s = tau_l if side == 0 else tau_r
                omega_s = self.omega_rl if side == 0 else self.omega_rr
                i_s = i_l if side == 0 else i_r
                # Only include motor back-EMF damping when current isn't rail-clamped
                d_mot = d_bemf_d_omega if abs(i_s) < 0.99 * p.max_motor_current_a else p.motor_viscous_nm_s
                # Linearized Pacejka slope d(Fx_tire)/d(omega)
                k_abs = abs(kappa_rear[side])
                bk = p.tire_b_lon * k_abs
                slope_norm = (p.tire_c_lon * p.tire_b_lon / (1.0 + bk * bk)) * math.cos(
                    p.tire_c_lon * math.atan(bk)
                )
                d_fx_d_omega = max(0.0, f_lim_rear[side] * sat_rear[side] * slope_norm * (r_w / denom_k_rear[side]))
                denom_imp = i_w + h * (d_mot + r_w * d_fx_d_omega)
                d_omega = (tau_s - fx_drive_rear[side] * r_w) / max(1e-8, denom_imp)
                omega_next = _clamp(omega_s + d_omega * h, min_omega, max_omega)
                if side == 0:
                    self.omega_rl = omega_next
                else:
                    self.omega_rr = omega_next

            # 7. Rigid-body planar equations of motion (CG frame) with Backward-Euler tire damping
            f_aero = 0.5 * AIR_DENSITY * p.aero_cda * self.vx * abs(self.vx)
            f_grade = m * G_MPS2 * g_sin

            dvx_num = (sum_fx - f_aero - f_grade) + m * self.vy * self.yaw_rate
            dvy_num = sum_fy - m * self.vx * self.yaw_rate
            dr_num = sum_mz

            self.vx = _clamp(
                self.vx + dvx_num * h / (m + h * d_fx_dvx_sum),
                -p.max_reverse_mps * 1.15,
                p.max_speed_mps * 1.15,
            )
            self.vy = _clamp(self.vy + dvy_num * h / (m + h * d_fy_dvy_sum), -1.5, 1.5)
            self.yaw_rate = _clamp(self.yaw_rate + dr_num * h / (i_z + h * d_mz_dr_sum), -12.0, 12.0)

            # Smooth low-speed kinematic blend below 0.16 m/s (eliminates low-speed slip jitter)
            abs_vx = abs(self.vx)
            if abs_vx < 0.16:
                w_kin = _clamp((0.16 - abs_vx) / 0.10, 0.0, 1.0)
                r_kin = (self.vx / l_w) * math.tan(self.steer)
                vy_kin = r_kin * l_r
                self.yaw_rate = (1.0 - w_kin) * self.yaw_rate + w_kin * r_kin
                self.vy = (1.0 - w_kin) * self.vy + w_kin * vy_kin

            # Update rear-axle midpoint world pose (midpoint yaw integration)
            v_rx = self.vx
            v_ry = self.vy - self.yaw_rate * l_r
            yaw_mid = self.yaw + 0.5 * self.yaw_rate * h
            cm, sm = math.cos(yaw_mid), math.sin(yaw_mid)
            self.x += (v_rx * cm - v_ry * sm) * h
            self.y += (v_rx * sm + v_ry * cm) * h
            self.yaw = wrap_angle(self.yaw + self.yaw_rate * h)

            # Integrate rolling angles; wrap rear mod 14*2*pi to keep 64:14 pinion phasing exact
            rear_mod = 14.0 * 2.0 * math.pi
            front_mod = 2.0 * math.pi
            self.wheel_angle_rl_rad = (self.wheel_angle_rl_rad + self.omega_rl * h) % rear_mod
            self.wheel_angle_rr_rad = (self.wheel_angle_rr_rad + self.omega_rr * h) % rear_mod
            self.wheel_angle_fl_rad = (self.wheel_angle_fl_rad + (v_wx_front[0] / r_w) * h) % front_mod
            self.wheel_angle_fr_rad = (self.wheel_angle_fr_rad + (v_wx_front[1] / r_w) * h) % front_mod

            # Filtered chassis accelerations (in body frame, for load transfer & pitch/roll)
            ax_inst = (sum_fx - f_aero - f_grade) / m
            ay_inst = sum_fy / m
            self.ax = 0.65 * self.ax + 0.35 * ax_inst
            self.ay = 0.65 * self.ay + 0.35 * ay_inst

        self.v = self.vx
        self.wheel_speed_mps = 0.5 * (self.omega_rl + self.omega_rr) * r_w
        self.friction_usage_pct = round(min(100.0, max_usage * 100.0), 1)
        self.traction_limited = any_limited
        if math.hypot(self.vx, self.vy) > 0.05:
            self.slip_angle_deg = math.degrees(math.atan2(self.vy, max(0.05, abs(self.vx))))
        else:
            self.slip_angle_deg = 0.0
        self.body_pitch_dyn_deg = _clamp(-self.ax * 0.14, -2.0, 2.0)
        self.body_roll_dyn_deg = _clamp(self.ay * 0.16, -2.5, 2.5)
        return self.yaw_rate

    def obb_corners(self) -> list[tuple[float, float]]:
        x_f = self.params.wheelbase_m + self.params.front_overhang_m
        x_r = -self.params.rear_overhang_m
        hw = 0.5 * self.params.width_m
        local_pts = [(x_f, hw), (x_r, hw), (x_r, -hw), (x_f, -hw)]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + lx * c - ly * s, self.y + lx * s + ly * c) for lx, ly in local_pts]

    def clearance_to_circle(self, cx: float, cy: float, radius: float) -> float:
        dx = cx - self.x
        dy = cy - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c

        x_min = -self.params.rear_overhang_m
        x_max = self.params.wheelbase_m + self.params.front_overhang_m
        hw = 0.5 * self.params.width_m
        clamped_x = max(x_min, min(x_max, lx))
        clamped_y = max(-hw, min(hw, ly))
        return math.hypot(lx - clamped_x, ly - clamped_y) - radius

    def within_bounds(self, width_m: float, height_m: float) -> bool:
        for px, py in self.obb_corners():
            if px < 0.0 or px > width_m or py < 0.0 or py > height_m:
                return False
        return True
