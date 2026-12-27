#!/usr/bin/env python3
"""Dynamics simulation of the reconstructed smart-car C-car (MuJoCo).

Builds a rigid-body + tire-contact model from params.py (Ackermann 4-wheel,
front servo steering, rear twin-motor differential drive) and runs:
  1) straight acceleration to 2 m/s then braking
  2) constant-radius left turn (steering ramp to u=0.7)
  3) sinusoidal slalom / double-lane-change manoeuvre
Outputs: MJCF XML, CSV traces, JSON summary, plots, report and top-view GIF.

Run: ~/cad-env/bin/python dynamics_sim.py
"""
from __future__ import annotations
import csv, json, math, os
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "outputs"); os.makedirs(OUT, exist_ok=True)
import importlib.util
_spec = importlib.util.spec_from_file_location("c_params", os.path.join(HERE, "params.py"))
P = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(P)

# ---------------- physical parameters (from CAD + literature) ----------------
M_CHASSIS = 0.70          # kg, plate + battery + PCB + motors + bumpers
M_WHEEL_F = 0.075         # kg each front wheel
M_WHEEL_R = 0.085         # kg each rear wheel + gearbox share
HUB_MASS = 0.012          # kg, simplified suspension/steering hub lumped mass
TOTAL_MASS = M_CHASSIS + 2*M_WHEEL_F + 2*M_WHEEL_R + 4*HUB_MASS + 2*HUB_MASS   # 1.092 kg
CG_Z = 0.045              # m
CG_X = -0.012             # slight rear bias (battery/rear motors)
I_ROLL, I_PITCH, I_YAW = 0.0024, 0.0054, 0.0068
WHEEL_R = P.WHEEL_RADIUS/1000.0
WHEEL_HALF_W = P.WHEEL_WIDTH/2000.0
FLOOR_FRICTION = 0.9
F_REAR = 0.0065
F_FRONT = 0.0045
MAX_TORQUE = 0.45         # N.m per rear wheel
KP_SPEED = 0.055
KI_SPEED = 0.12


def make_mjcf():
    """MJCF with double-wishbone-like compliance approximated by 4 independent
    vertical suspension prismatic joints (k=600 N/m, c=18 N.s/m, travel +-10 mm)."""
    wq = "0.70710678 0.70710678 0 0"   # cylinder axis Z -> Y
    fz = 0.0325 - CG_Z
    fl_y = P.KINGPIN_HALF_TRACK/1000.0
    scrub = P.SCRUB_OFFSET/1000.0
    fx = P.X_FRONT/1000.0
    rx = P.X_REAR/1000.0
    ry = P.REAR_WHEEL_HALF_TRACK/1000.0
    def inertia(m):
        L = 2*WHEEL_HALF_W
        idia = m*(3*WHEEL_R**2 + L**2)/12.0
        iax = 0.5*m*WHEEL_R**2
        return idia, iax, idia
    wif = inertia(M_WHEEL_F); wir = inertia(M_WHEEL_R)
    tire = lambda nm: (f'<geom name="{nm}_tire" type="cylinder" size="{WHEEL_R:.4f} {WHEEL_HALF_W:.4f}" '
                       f'quat="{wq}" mass="0" friction="{FLOOR_FRICTION} 0.02 0.002" condim="3"/>')
    rim = lambda nm: (f'<geom name="{nm}_rim" type="cylinder" size="{WHEEL_R*0.6:.4f} {WHEEL_HALF_W*1.02:.4f}" '
                      f'quat="{wq}" mass="0" contype="0" conaffinity="0" rgba="0.75 0.78 0.82 1"/>')
    def spin_body(nm, yoff, m, I):
        return f'''<body name="{nm}" pos="0 {yoff:.4f} 0">
          <joint name="{nm}_spin" type="hinge" axis="0 1 0" damping="0.0006" armature="0.0002"/>
          <inertial pos="0 0 0" mass="{m:.4f}" diaginertia="{I[0]:.3e} {I[1]:.3e} {I[2]:.3e}"/>
          {tire(nm)}
          {rim(nm)}
        </body>'''
    front_blocks = ""
    for side, tag in ((+1, "FL"), (-1, "FR")):
        y = side*fl_y
        front_blocks += f'''
      <body name="{tag}_susp" pos="{fx:.4f} {y:.4f} {fz:.4f}">
        <joint name="{tag}_susp" type="slide" axis="0 0 1" stiffness="1200" damping="45" range="-0.012 0.008"/>
        <inertial pos="0 0 0" mass="0.012" diaginertia="2e-5 2e-5 2e-5"/>
        <body name="{tag}_steer_hub" pos="0 0 0">
          <joint name="{tag}_steer" type="hinge" axis="0 0 1" damping="0.05" armature="0.002" range="-0.6 0.6"/>
          <inertial pos="0 0 0" mass="0.012" diaginertia="2e-5 2e-5 2e-5"/>
          {spin_body(tag, side*scrub, M_WHEEL_F, wif)}
        </body>
      </body>'''
    rear_blocks = ""
    for side, tag in ((+1, "RL"), (-1, "RR")):
        y = side*ry
        rear_blocks += f'''
      <body name="{tag}_susp" pos="{rx:.4f} {y:.4f} {fz:.4f}">
        <joint name="{tag}_susp" type="slide" axis="0 0 1" stiffness="1200" damping="45" range="-0.012 0.008"/>
        <inertial pos="0 0 0" mass="0.012" diaginertia="2e-5 2e-5 2e-5"/>
        {spin_body(tag, 0.0, M_WHEEL_R, wir)}
      </body>'''
    xml = f'''<mujoco model="smartcar_c_ackermann">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" iterations="60" ls_iterations="30"/>
  <default>
    <geom contype="1" conaffinity="1" condim="3" friction="0.9 0.02 0.002"/>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.86 0.89 0.93" rgb2="0.74 0.79 0.86" width="256" height="256"/>
    <material name="gridmat" texture="grid" texrepeat="12 12" reflectance="0.1"/>
  </asset>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" diffuse="0.9 0.9 0.9"/>
    <geom name="floor" type="plane" size="8 8 0.1" material="gridmat" friction="0.9 0.02 0.002" condim="3"/>
    <body name="chassis" pos="0 0 {CG_Z+0.0021:.4f}">
      <freejoint name="root"/>
      <inertial pos="{CG_X:.4f} 0 0" mass="{M_CHASSIS:.4f}" diaginertia="{I_ROLL:.5f} {I_PITCH:.5f} {I_YAW:.5f}"/>
      <geom name="plate" type="box" pos="0 0 {0.0165-CG_Z:.4f}" size="0.145 0.060 0.0015" rgba="0.15 0.17 0.20 1"/>
      <geom name="battery" type="box" pos="-0.055 0 {0.028-CG_Z:.4f}" size="0.050 0.020 0.010" rgba="0.62 0.22 0.22 1"/>
      <geom name="pcb" type="box" pos="0.090 0 {0.0508-CG_Z:.4f}" size="0.0375 0.0225 0.0008" rgba="0.10 0.45 0.24 1"/>
      <geom name="bridge" type="box" pos="{fx:.4f} 0 {0.069-CG_Z:.4f}" size="0.008 0.081 0.003" rgba="0.30 0.55 0.65 1" contype="0" conaffinity="0"/>
      {front_blocks}
      {rear_blocks}
    </body>
  </worldbody>
  <actuator>
    <position name="steer_FL" joint="FL_steer" kp="10" kv="0.4" ctrlrange="-0.6 0.6"/>
    <position name="steer_FR" joint="FR_steer" kp="10" kv="0.4" ctrlrange="-0.6 0.6"/>
    <motor name="drive_RL" joint="RL_spin" gear="1" ctrlrange="{-MAX_TORQUE} {MAX_TORQUE}"/>
    <motor name="drive_RR" joint="RR_spin" gear="1" ctrlrange="{-MAX_TORQUE} {MAX_TORQUE}"/>
  </actuator>
</mujoco>'''
    return xml


class CarSim:
    def __init__(self):
        self.xml = make_mjcf()
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.id = lambda t, n: mujoco.mj_name2id(self.model, t, n)
        self.jq = lambda n: self.model.jnt_qposadr[self.id(mujoco.mjtObj.mjOBJ_JOINT, n)]
        self.jv = lambda n: self.model.jnt_dofadr[self.id(mujoco.mjtObj.mjOBJ_JOINT, n)]
        self.act = lambda n: self.id(mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.geom = lambda n: self.id(mujoco.mjtObj.mjOBJ_GEOM, n)
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        # qpos free joint: x,y,z, quat (w,x,y,z)
        self.data.qpos[0:3] = [0, 0, CG_Z + 0.0021]
        self.data.qpos[3:7] = [1, 0, 0, 0]
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    def state(self):
        q = self.data.qpos; v = self.data.qvel
        x, y, z = q[0], q[1], q[2]
        w, qx, qy, qz = q[3:7]
        yaw = math.atan2(2*(w*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
        # roll / pitch approx from quaternion
        sinr = 2*(w*qx + qy*qz); cosr = 1 - 2*(qx*qx + qy*qy)
        roll = math.atan2(sinr, cosr)
        sinp = 2*(w*qy - qz*qx)
        pitch = math.asin(max(-1, min(1, sinp)))
        vx, vy = v[0], v[1]
        vlong = vx*math.cos(yaw) + vy*math.sin(yaw)
        vlat = -vx*math.sin(yaw) + vy*math.cos(yaw)
        wz = v[5] if len(v) > 5 else 0.0
        return {"x": x, "y": y, "z": z, "yaw": yaw, "vlong": vlong, "vlat": vlat,
                "vx": vx, "vy": vy, "wz": wz, "roll": roll, "pitch": pitch,
                "steerL": q[self.jq("FL_steer")], "steerR": q[self.jq("FR_steer")],
                "wRL": v[self.jv("RL_spin")], "wRR": v[self.jv("RR_spin")],
                "wFL": v[self.jv("FL_spin")], "wFR": v[self.jv("FR_spin")]}

    def wheel_normal_forces(self):
        forces = {k: 0.0 for k in ("FL_tire", "FR_tire", "RL_tire", "RR_tire")}
        gmap = {self.geom(k): k for k in forces}
        f = np.zeros(6)
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            g1, g2 = c.geom1, c.geom2
            if g1 in gmap or g2 in gmap:
                mujoco.mj_contactForce(self.model, self.data, i, f)
                key = gmap.get(g1, gmap.get(g2))
                forces[key] += max(0.0, f[0])
        return forces

    def run(self, duration, u_func, v_target_func, dt_log=0.02, stop_at=None):
        n = int(round(duration/self.dt)); log_every = max(1, int(round(dt_log/self.dt)))
        rows = []
        iRL = np.zeros(2); iint = 0.0
        for step in range(n + 1):
            t = step*self.dt
            try:
                u = float(np.clip(u_func(t, self.state()), -1, 1))
            except TypeError:
                u = float(np.clip(u_func(t), -1, 1))
            st = P.steering_state(u)
            self.data.ctrl[self.act("steer_FL")] = st["theta_l"]
            self.data.ctrl[self.act("steer_FR")] = st["theta_r"]
            s = self.state()
            # rear wheel speed differential targets (Ackermann / dual-motor electronic diff)
            v_t = max(0.0, float(v_target_func(t)))
            R = st["turn_radius"]
            if R is None:
                vL, vR = v_t, v_t
            elif u >= 0:  # left turn
                vL = v_t*(R - P.REAR_WHEEL_HALF_TRACK/1000.0)/R
                vR = v_t*(R + P.REAR_WHEEL_HALF_TRACK/1000.0)/R
            else:
                vL = v_t*(R + P.REAR_WHEEL_HALF_TRACK/1000.0)/R
                vR = v_t*(R - P.REAR_WHEEL_HALF_TRACK/1000.0)/R
            wL_t, wR_t = vL/WHEEL_R, vR/WHEEL_R
            eL, eR = wL_t - s["wRL"], wR_t - s["wRR"]
            iRL[0] = np.clip(iRL[0] + eL*self.dt, -5, 5)
            iRL[1] = np.clip(iRL[1] + eR*self.dt, -5, 5)
            tqL = np.clip(KP_SPEED*eL + KI_SPEED*iRL[0], -MAX_TORQUE, MAX_TORQUE)
            tqR = np.clip(KP_SPEED*eR + KI_SPEED*iRL[1], -MAX_TORQUE, MAX_TORQUE)
            self.data.ctrl[self.act("drive_RL")] = tqL
            self.data.ctrl[self.act("drive_RR")] = tqR
            if step % log_every == 0:
                row = {"t": t, "u": u, "v_target": v_t, "tqL": tqL, "tqR": tqR,
                       "R_cmd": R if R is not None else 0.0}
                row.update(s)
                rows.append(row)
            if step < n:
                mujoco.mj_step(self.model, self.data)
                # guard against divergence
                if not np.isfinite(self.data.qpos).all() or abs(self.data.qpos[0]) > 100:
                    print("WARNING: simulation diverged at", t); break
            if stop_at and stop_at(self, t):
                break
        return rows


# ------------------------------- scenarios -------------------------------
def min_fz(rows, tmin=0.5):
    vals = []
    for r in rows:
        if r["t"] >= tmin:
            vals.extend([r["Fz_FL"], r["Fz_FR"], r["Fz_RL"], r["Fz_RR"]])
    return float(min(vals)) if vals else None


def run_all():
    sim = CarSim()
    with open(os.path.join(OUT, "c_car.xml"), "w") as f:
        f.write(sim.xml)
    result = {}

    # Scenario 1: acceleration 0 -> 2.0 m/s, hold, then brake (target 0)
    sim.reset()
    T1 = 6.0
    def uA(t): return 0.0
    def vA(t):
        if t < 3.0: return min(2.0, 1.2*t)      # ramp to 2 m/s within ~1.7 s
        if t < 4.0: return 2.0
        return 0.0                              # brake / stop
    rowsA = sim.run(T1, uA, vA, dt_log=0.02)
    # metrics
    t_2 = next((r["t"] for r in rowsA if r["vlong"] >= 1.99), None)
    vmax = max(r["vlong"] for r in rowsA)
    # stopping distance from brake start
    i_brake = next((i for i, r in enumerate(rowsA) if r["t"] >= 4.0), 0)
    x_b = rowsA[i_brake]["x"] if i_brake < len(rowsA) else 0
    stop_row = next((r for r in rowsA[i_brake:] if abs(r["vlong"]) < 0.05), None)
    stop_dist = (stop_row["x"] - x_b) if stop_row else None
    result["accel_brake"] = {"t_0_to_2ms": t_2, "v_max": vmax,
                             "brake_stop_dist_m": stop_dist,
                             "brake_time_s": (stop_row["t"] - 4.0) if stop_row else None,
                             "max_pitch_deg": float(np.degrees(max(abs(r["pitch"]) for r in rowsA)))}
    # Scenario 2: constant-radius left turn (ramp steering to u=0.7 after speed settles)
    sim.reset()
    T2 = 7.0
    def uB(t):
        return 0.0 if t < 1.5 else (0.7*min(1.0, (t-1.5)/0.6))
    def vB(t):
        if t < 1.0: return min(1.5, 1.5*t)
        return 1.5
    rowsB = sim.run(T2, uB, vB, dt_log=0.02)
    # steady window 5.5..6.8 s
    win = [r for r in rowsB if 5.3 <= r["t"] <= 6.8]
    if win:
        wavg = float(np.mean([r["wz"] for r in win]))
        vavg = float(np.mean([r["vlong"] for r in win]))
        R_act = vavg/abs(wavg) if abs(wavg) > 1e-3 else None
        lat_ss = vavg*abs(wavg)
        roll_ss = float(np.degrees(np.mean([r["roll"] for r in win])))
        vlat_ss = float(np.mean([r["vlat"] for r in win]))
    else:
        wavg = vavg = R_act = lat_ss = roll_ss = vlat_ss = None
    st07 = P.steering_state(0.7)
    result["constant_turn"] = {"u": 0.7, "v_target": 1.5,
                               "kinematic_R_mm": st07["turn_radius"],
                               "kinematic_inner_deg": float(np.degrees(st07["inner"])),
                               "kinematic_outer_deg": float(np.degrees(st07["outer"])),
                               "yaw_rate_ss_rad_s": wavg, "v_ss_m_s": vavg,
                               "radius_actual_mm": (R_act*1000 if R_act else None),
                               "lat_accel_ss_m_s2": lat_ss, "vlat_ss": vlat_ss,
                               "roll_ss_deg": roll_ss,
                               "max_roll_deg": float(np.degrees(max(abs(r["roll"]) for r in rowsB))),
                               "max_lat_accel": float(max(abs(r["vlong"]*r["wz"]) for r in rowsB))}
    # Scenario 3: closed-loop slalom (track y_ref(s) = A sin(2*pi*s/lambda)) at 1.5 m/s
    sim.reset()
    T3 = 6.5
    SLALOM_A, SLALOM_LAM = 0.30, 4.0
    K_WAVE = 2*math.pi/SLALOM_LAM
    x0_ref = [None]
    def uC(t, s):
        if t < 1.0:
            x0_ref[0] = s["x"]          # weave origin = vehicle x when the manoeuvre starts
            return 0.0
        if x0_ref[0] is None:
            x0_ref[0] = s["x"]
        xr = s["x"] - x0_ref[0]
        y_ref = SLALOM_A*math.sin(K_WAVE*xr)
        yaw_ref = math.atan(SLALOM_A*K_WAVE*math.cos(K_WAVE*xr))
        eh = (yaw_ref - s["yaw"] + math.pi) % (2*math.pi) - math.pi
        ey = y_ref - s["y"]
        v = max(0.6, s["vlong"])
        dydx = SLALOM_A*K_WAVE*math.cos(K_WAVE*xr)
        d2ydx2 = -SLALOM_A*K_WAVE**2*math.sin(K_WAVE*xr)
        kappa_ref = d2ydx2 / (1.0 + dydx**2)**1.5
        delta_ff = math.atan(P.WHEELBASE/1000.0 * kappa_ref)
        delta = delta_ff + eh + math.atan(3.0*ey/v)   # feedforward + Stanley-like feedback [rad]
        u = delta / math.radians(25.0)        # ~mean steer angle at |u|=1
        return max(-1.0, min(1.0, u))
    def vC(t):
        if t < 1.0: return min(1.5, 1.5*t)
        return 1.5
    rowsC = sim.run(T3, uC, vC, dt_log=0.02)
    x0_val = next(r["x"] for r in rowsC if r["t"] >= 1.0)
    for r in rowsC:
        r["y_ref"] = SLALOM_A*math.sin(K_WAVE*(r["x"] - x0_val))
    max_lat = max(abs(r["y"]) for r in rowsC)
    track = [abs(r["y"] - r["y_ref"]) for r in rowsC if r["t"] >= 1.0]
    result["slalom"] = {"v_target": 1.5, "ref_amplitude_m": SLALOM_A, "ref_wavelength_m": SLALOM_LAM,
                        "controller": "delta = atan(L*kappa_ref) + heading_err + atan(3.0*lat_err/v)",
                        "max_lateral_y_m": max_lat,
                        "max_tracking_error_m": float(max(track)),
                        "final_y_m": rowsC[-1]["y"], "final_y_ref_m": rowsC[-1]["y_ref"],
                        "max_roll_deg": float(np.degrees(max(abs(r["roll"]) for r in rowsC))),
                        "max_lat_accel_m_s2": float(max(abs(r["vlong"]*r["wz"]) for r in rowsC))}
    result["model"] = {"total_mass_kg": TOTAL_MASS, "chassis_kg": M_CHASSIS,
                       "wheel_kg": [M_WHEEL_F, M_WHEEL_F, M_WHEEL_R, M_WHEEL_R],
                       "cg_z_m": CG_Z, "cg_x_m": CG_X, "wheelbase_m": P.WHEELBASE/1000,
                       "front_track_m": 2*P.FRONT_WHEEL_HALF_TRACK/1000,
                       "rear_track_m": 2*P.REAR_WHEEL_HALF_TRACK/1000,
                       "tire_radius_m": WHEEL_R, "friction": FLOOR_FRICTION,
                       "max_rear_torque_Nm": MAX_TORQUE,
                       "timestep_s": sim.dt}
    return rowsA, rowsB, rowsC, result, sim


def write_csv(name, rows):
    if not rows: return
    keys = list(rows[0].keys())
    with open(os.path.join(OUT, name), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
        for r in rows: w.writerow(r)


def plot_results(rowsA, rowsB, rowsC, res):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    # 1) steering / Ackermann from reconstructed linkage
    us = np.linspace(-1, 1, 201); sts = [P.steering_state(u) for u in us]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6.2), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    a1.plot(us, [np.degrees(s["inner"]) for s in sts], 'b', lw=2.2, label="inner wheel")
    a1.plot(us, [np.degrees(s["outer"]) for s in sts], 'orange', lw=2.2, label="outer wheel")
    a1.plot(us, [np.degrees(s["ideal_outer"]) for s in sts], 'k--', lw=1.2, label="ideal Ackermann outer")
    a1.set_ylabel("steering angle [deg]"); a1.set_title("C-car reconstructed linkage steering (u>0 left turn)")
    a1.legend(loc="upper left", fontsize=9)
    a2.plot(us, [np.degrees(s["outer_error"]) for s in sts], color="#b13d9c", lw=2)
    a2.axhline(0, color="k", lw=0.7); a2.set_xlabel("u (+1 = full left)"); a2.set_ylabel("outer error [deg]")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "steering_ackermann.png"), dpi=160); plt.close(fig)

    # 2) straight accel / brake
    t = [r["t"] for r in rowsA]; v = [r["vlong"] for r in rowsA]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.2, 6.0), sharex=True)
    a1.plot(t, v, 'b', lw=2); a1.axhline(2.0, color="gray", ls="--", lw=0.8)
    a1.set_ylabel("vehicle speed [m/s]"); a1.set_title("Straight-line acceleration 0->2 m/s then braking")
    a2.plot(t, [r["tqL"] for r in rowsA], color="#1f77b4", label="rear-left torque", lw=2.4)
    a2.plot(t, [r["tqR"] for r in rowsA], color="#ff7f0e", label="rear-right torque", lw=1.4, ls="--")
    a2.set_xlabel("time [s]"); a2.set_ylabel("motor torque [N.m]"); a2.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "dynamics_accel_brake.png"), dpi=160); plt.close(fig)

    # 3) constant radius turn: trajectory + time histories
    fig, axs = plt.subplots(1, 2, figsize=(12.5, 5.2))
    ax = axs[0]
    ax.plot([r["x"] for r in rowsB], [r["y"] for r in rowsB], 'b', lw=2)
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        i = min(len(rowsB)-1, int(frac*(len(rowsB)-1)))
        r = rowsB[i]; draw_car(ax, r["x"], r["y"], r["yaw"], r["u"], alpha=0.25)
    ax.set_aspect("equal", "box"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title("Constant-radius left turn (v=1.5 m/s, u=0.7)")
    ax = axs[1]
    t = [r["t"] for r in rowsB]
    yaw_unwrapped = np.degrees(np.unwrap([r["yaw"] for r in rowsB]))
    ax.plot(t, yaw_unwrapped, lw=1.8, label="yaw angle [deg]")
    ax2 = ax.twinx()
    ax2.plot(t, [r["vlong"]*r["wz"] for r in rowsB], color="orange", lw=1.6, label="a_y = v*wz")
    ax.set_xlabel("time [s]"); ax.set_ylabel("yaw angle [deg]"); ax2.set_ylabel("lateral accel [m/s²]", color="orange")
    ax.set_title("Yaw response / lateral acceleration")
    ax2.grid(False)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "dynamics_constant_turn.png"), dpi=160); plt.close(fig)

    # 4) slalom trajectory (top) + roll / lateral accel (bottom)
    fig, (ax, axr) = plt.subplots(2, 1, figsize=(9.6, 9.0), gridspec_kw={"height_ratios": [1.25, 1.0]})
    ax.plot([r["x"] for r in rowsC], [r["y_ref"] for r in rowsC], '--', color="0.55", lw=1.6, label="reference path")
    ax.plot([r["x"] for r in rowsC], [r["y"] for r in rowsC], 'darkorange', lw=2.2, label="simulated path")
    for frac in np.linspace(0, 1, 7):
        i = min(len(rowsC)-1, int(frac*(len(rowsC)-1)))
        r = rowsC[i]; draw_car(ax, r["x"], r["y"], r["yaw"], r["u"], alpha=0.22, color="darkorange")
    ax.set_aspect("equal", "box"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_ylim(-1.45, 1.45)
    ax.set_title(f"Closed-loop slalom: y_ref={res['slalom']['ref_amplitude_m']} sin(2pi s/{res['slalom']['ref_wavelength_m']}), v=1.5 m/s")
    ax.legend(loc="upper left", fontsize=8)
    t = [r["t"] for r in rowsC]
    axr.plot(t, [np.degrees(r["roll"]) for r in rowsC], 'purple', lw=1.6, label="roll [deg]")
    axr.set_xlabel("time [s]"); axr.set_ylabel("roll [deg]", color="purple")
    ax2 = axr.twinx()
    ax2.plot(t, [r["vlong"]*r["wz"] for r in rowsC], color="teal", lw=1.5)
    ax2.set_ylabel("lateral accel [m/s²]", color="teal"); ax2.grid(False)
    axr.set_title("Slalom roll and lateral acceleration")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "dynamics_slalom.png"), dpi=160); plt.close(fig)


def draw_car(ax, x, y, yaw, u, alpha=0.3, color="#2f6db3"):
    c, s = math.cos(yaw), math.sin(yaw)
    def tf(lx, ly): return (x + lx*c - ly*s, y + lx*s + ly*c)
    plate = [tf(-0.145, -0.060), tf(0.145, -0.060), tf(0.145, 0.060), tf(-0.145, 0.060)]
    ax.add_patch(Polygon(plate, closed=True, fc=color, ec="none", alpha=alpha))
    st = P.steering_state(u)
    wheels = [(P.X_FRONT/1000, P.FRONT_WHEEL_HALF_TRACK/1000, st["theta_l"]),
              (P.X_FRONT/1000, -P.FRONT_WHEEL_HALF_TRACK/1000, st["theta_r"]),
              (P.X_REAR/1000, P.REAR_WHEEL_HALF_TRACK/1000, 0.0),
              (P.X_REAR/1000, -P.REAR_WHEEL_HALF_TRACK/1000, 0.0)]
    for wx, wy, th in wheels:
        # wheel center in vehicle coords (front wheels rotate about kingpin with scrub offset)
        if abs(th) > 1e-9 and wx > 0:
            kx, ky = P.X_FRONT/1000, (P.KINGPIN_HALF_TRACK/1000)*(1 if wy > 0 else -1)
            ox, oy = 0.0, (P.SCRUB_OFFSET/1000)*(1 if wy > 0 else -1)
            cc, ss = math.cos(th), math.sin(th)
            wx, wy = kx + ox*cc - oy*ss, ky + ox*ss + oy*cc
        hx, hy = WHEEL_R, WHEEL_HALF_W
        pts = []
        for lx, ly in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)):
            cc, ss = math.cos(th), math.sin(th)
            rx, ry = lx*cc - ly*ss, lx*ss + ly*cc
            pts.append(tf(wx+rx, wy+ry))
        ax.add_patch(Polygon(pts, closed=True, fc="#22252a", ec="none", alpha=0.75, zorder=3))


def make_gif(rows, name="dynamics_slalom.gif", dt_frame=0.06):
    from matplotlib.animation import FuncAnimation, PillowWriter
    sub = rows[::max(1, int(round(dt_frame/0.02)))]
    xs = [r["x"] for r in rows]; ys = [r["y"] for r in rows]
    pad = 0.25
    fig, ax = plt.subplots(figsize=(6.2, 4.8))
    def upd(i):
        ax.clear(); r = sub[i]
        ax.plot(xs, ys, color="#bbbbbb", lw=1.0)
        draw_car(ax, r["x"], r["y"], r["yaw"], r["u"], alpha=0.7, color="#2f6db3")
        ax.set_xlim(min(xs)-pad, max(xs)+pad); ax.set_ylim(min(ys)-pad, max(ys)+pad)
        ax.set_aspect("equal", "box"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.grid(True, alpha=0.3)
        ax.set_title(f"Slalom dynamics  t={r['t']:.2f}s  v={r['vlong']:.2f} m/s  u={r['u']:+.2f}")
    anim = FuncAnimation(fig, upd, frames=len(sub), interval=60)
    anim.save(os.path.join(OUT, name), writer=PillowWriter(fps=16)); plt.close(fig)


def main():
    rowsA, rowsB, rowsC, res, sim = run_all()
    write_csv("trace_accel_brake.csv", rowsA); write_csv("trace_constant_turn.csv", rowsB); write_csv("trace_slalom.csv", rowsC)
    with open(os.path.join(OUT, "dynamics_summary.json"), "w") as f:
        json.dump(res, f, indent=2)
    plot_results(rowsA, rowsB, rowsC, res)
    try:
        make_gif(rowsC, "dynamics_slalom.gif")
    except Exception as e:
        print("GIF failed:", e)
    print(json.dumps(res, indent=2))
    print("Done. Outputs in", OUT)


if __name__ == "__main__":
    main()
