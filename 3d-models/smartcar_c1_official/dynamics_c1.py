#!/usr/bin/env python3
"""MuJoCo dynamics simulation of the official BoshiweiLong C1 car model.

Geometry / kinematics from params_c1.py:
  wheelbase 0.200 m, track 0.155 m, tyre D64x27 mm, front kingpins at
  x=+0.100 m, y=+-0.0635 m with 14.0 mm scrub (0 mm trail), front kingpin
  coil-spring suspension, rigid rear axle with equivalent tyre compliance,
  2x RS-380 rear drive with 64T:14T gears (4.57:1), vertical S-U400 servo.

Run:  ~/cad-env/bin/python dynamics_c1.py
"""
from __future__ import annotations
import csv, importlib.util, json, math, os
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "outputs"); os.makedirs(OUT, exist_ok=True)
_spec = importlib.util.spec_from_file_location("c1_params", os.path.join(HERE, "params_c1.py"))
P = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(P)

# ---------------- physical parameters ----------------
M_CHASSIS = 0.536         # sprung mass: pan, servo, motors, cage, wires, battery/electronics allowance
M_STEER = 0.002           # each front steer knuckle (lumped)
M_WHEEL_F = 0.043         # each front wheel (tyre + rim)
M_WHEEL_R = 0.067         # each rear wheel + spur gear
TOTAL_MASS = M_CHASSIS + 2*M_STEER + 2*M_WHEEL_F + 2*M_WHEEL_R   # 0.76 kg
CG_Z = 0.038              # m
CG_X = -0.010             # slight rear bias (motors / rear frame)
I_ROLL, I_PITCH, I_YAW = 0.0019, 0.0045, 0.0058
WHEEL_R = P.WHEEL_RADIUS/1000.0
WHEEL_HALF_W = P.WHEEL_WIDTH/2000.0
FLOOR_FRICTION = 0.9
MAX_TORQUE = 0.28         # N.m per rear wheel (RS-380, 64:14=4.57:1, ~0.062 Nm * 4.57)
KP_SPEED = 0.055
KI_SPEED = 0.16


def wheel_xml(name, mass, inertia):
    wq = "0.70710678 0.70710678 0 0"
    i1, i2, i3 = inertia
    return f'''<body name="{name}" pos="0 0 0">
          <joint name="{name}_spin" type="hinge" axis="0 1 0" damping="0.0004" armature="0.00008"/>
          <inertial pos="0 0 0" mass="{mass:.4f}" diaginertia="{i1:.3e} {i2:.3e} {i3:.3e}"/>
          <geom name="{name}_tire" type="cylinder" size="{WHEEL_R:.4f} {WHEEL_HALF_W:.4f}" quat="{wq}" mass="0"
                friction="{FLOOR_FRICTION} 0.02 0.002" condim="3" solref="0.02 1"/>
          <geom name="{name}_rim" type="cylinder" size="{WHEEL_R*0.72:.4f} {WHEEL_HALF_W*1.02:.4f}" quat="{wq}" mass="0"
                contype="0" conaffinity="0" rgba="0.86 0.10 0.10 1"/>
        </body>'''


def make_mjcf():
    def wheel_inertia(m):
        L = 2*WHEEL_HALF_W
        idia = m*(3*WHEEL_R**2 + L**2)/12.0
        iax = 0.5*m*WHEEL_R**2
        return idia, iax, idia
    wif = wheel_inertia(M_WHEEL_F); wir = wheel_inertia(M_WHEEL_R)
    fz = 0.032 - CG_Z
    fx = P.X_FRONT/1000.0; rx = P.X_REAR/1000.0
    kx = P.X_KINGPIN/1000.0; ky = P.Y_KINGPIN/1000.0
    half_track = P.HALF_TRACK/1000.0
    wdx = (P.X_FRONT - P.X_KINGPIN)/1000.0           # -0.0175
    wdy = half_track - ky                             # 0.0365
    front = ""
    for side, tag in ((+1, "FL"), (-1, "FR")):
        front += f'''
      <body name="{tag}_susp" pos="{kx:.4f} {side*ky:.4f} {fz:.4f}">
        <joint name="{tag}_susp" type="slide" axis="0 0 1" stiffness="1800" damping="18" range="-0.0045 0.0045"/>
        <inertial pos="0 0 0" mass="0.0005" diaginertia="1e-6 1e-6 1e-6"/>
        <body name="{tag}_steer" pos="0 0 0">
          <joint name="{tag}_steer" type="hinge" axis="0 0 1" damping="0.04" armature="0.0012" range="-0.6 0.6"/>
          <inertial pos="0 0 0" mass="0.0015" diaginertia="3e-6 3e-6 3e-6"/>
          <body name="{tag}_wheel" pos="{wdx:.4f} {side*wdy:.4f} 0">
            {wheel_xml(tag, M_WHEEL_F, wif)}
          </body>
        </body>
      </body>'''
    rear = ""
    for side, tag in ((+1, "RL"), (-1, "RR")):
        rear += f'''
      <body name="{tag}_susp" pos="{rx:.4f} {side*half_track:.4f} {fz:.4f}">
        <joint name="{tag}_susp" type="slide" axis="0 0 1" stiffness="3500" damping="30" range="-0.004 0.004"/>
        <inertial pos="0 0 0" mass="0.0005" diaginertia="1e-6 1e-6 1e-6"/>
        <body name="{tag}" pos="0 0 0">
          <joint name="{tag}_spin" type="hinge" axis="0 1 0" damping="0.0004" armature="0.00008"/>
          <inertial pos="0 0 0" mass="{M_WHEEL_R:.4f}" diaginertia="{wir[0]:.3e} {wir[1]:.3e} {wir[2]:.3e}"/>
          <geom name="{tag}_tire" type="cylinder" size="{WHEEL_R:.4f} {WHEEL_HALF_W:.4f}" quat="0.70710678 0.70710678 0 0" mass="0"
                friction="{FLOOR_FRICTION} 0.02 0.002" condim="3" solref="0.02 1"/>
          <geom name="{tag}_rim" type="cylinder" size="{WHEEL_R*0.72:.4f} {WHEEL_HALF_W*1.02:.4f}" quat="0.70710678 0.70710678 0 0" mass="0"
                contype="0" conaffinity="0" rgba="0.86 0.10 0.10 1"/>
        </body>
      </body>'''
    xml = f'''<mujoco model="boshi_c1_official">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" iterations="80" ls_iterations="40" cone="elliptic" noslip_iterations="3" impratio="10"/>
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
    <body name="chassis" pos="0 0 {CG_Z+0.002:.4f}">
      <freejoint name="root"/>
      <inertial pos="{CG_X:.4f} 0 0" mass="{M_CHASSIS:.4f}" diaginertia="{I_ROLL:.5f} {I_PITCH:.5f} {I_YAW:.5f}"/>
      <geom name="pan_main" type="box" pos="0.000 0 {0.0110-CG_Z:.4f}" size="0.062 0.066 0.0020" rgba="0.14 0.145 0.155 1"/>
      <geom name="pan_nose" type="box" pos="0.102 0 {0.0110-CG_Z:.4f}" size="0.042 0.044 0.0020" rgba="0.14 0.145 0.155 1"/>
      <geom name="pan_rear_pod" type="box" pos="-0.092 0 {0.0110-CG_Z:.4f}" size="0.030 0.050 0.0020" rgba="0.14 0.145 0.155 1"/>
      <geom name="servo_tower" type="box" pos="0.129 0 {0.0458-CG_Z:.4f}" size="0.0085 0.0138 0.0327" rgba="0.12 0.125 0.135 1" contype="0" conaffinity="0"/>
      <geom name="servo" type="box" pos="0.1295 0 {0.0420-CG_Z:.4f}" size="0.0190 0.0100 0.0200" rgba="0.10 0.105 0.115 1" contype="0" conaffinity="0"/>
      <geom name="motor_L" type="cylinder" pos="{P.MOTOR_CENTER_X/1000.0:.4f} 0.024 {P.MOTOR_Z/1000.0-CG_Z:.4f}" size="0.01385 0.019" quat="0.70710678 0.70710678 0 0" rgba="0.77 0.79 0.82 1" contype="0" conaffinity="0"/>
      <geom name="motor_R" type="cylinder" pos="{P.MOTOR_CENTER_X/1000.0:.4f} -0.024 {P.MOTOR_Z/1000.0-CG_Z:.4f}" size="0.01385 0.019" quat="0.70710678 0.70710678 0 0" rgba="0.77 0.79 0.82 1" contype="0" conaffinity="0"/>
      <geom name="rear_pod_L" type="box" pos="-0.092 0.0475 {0.029-CG_Z:.4f}" size="0.030 0.0025 0.017" rgba="0.12 0.125 0.135 1" contype="0" conaffinity="0"/>
      <geom name="rear_pod_R" type="box" pos="-0.092 -0.0475 {0.029-CG_Z:.4f}" size="0.030 0.0025 0.017" rgba="0.12 0.125 0.135 1" contype="0" conaffinity="0"/>
      {front}
      {rear}
    </body>
  </worldbody>
  <actuator>
    <position name="steer_FL" joint="FL_steer" kp="80" kv="1.5" ctrlrange="-0.6 0.6" forcerange="-0.78 0.78"/>
    <position name="steer_FR" joint="FR_steer" kp="80" kv="1.5" ctrlrange="-0.6 0.6" forcerange="-0.78 0.78"/>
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
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0:3] = [0, 0, CG_Z + 0.002]
        self.data.qpos[3:7] = [1, 0, 0, 0]
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    def state(self):
        q = self.data.qpos; v = self.data.qvel
        x, y, z = q[0], q[1], q[2]
        w, qx, qy, qz = q[3:7]
        yaw = math.atan2(2*(w*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
        roll = math.atan2(2*(w*qx + qy*qz), 1 - 2*(qx*qx + qy*qy))
        pitch = math.asin(max(-1, min(1, 2*(w*qy - qz*qx))))
        vx, vy = v[0], v[1]
        vlong = vx*math.cos(yaw) + vy*math.sin(yaw)
        vlat = -vx*math.sin(yaw) + vy*math.cos(yaw)
        return {"x": x, "y": y, "z": z, "yaw": yaw, "vlong": vlong, "vlat": vlat,
                "vx": vx, "vy": vy, "wz": v[5], "roll": roll, "pitch": pitch,
                "steerL": q[self.jq("FL_steer")], "steerR": q[self.jq("FR_steer")],
                "wRL": v[self.jv("RL_spin")], "wRR": v[self.jv("RR_spin")],
                "wFL": v[self.jv("FL_spin")], "wFR": v[self.jv("FR_spin")]}

    def run(self, duration, u_func, v_target_func, dt_log=0.02):
        n = int(round(duration/self.dt)); log_every = max(1, int(round(dt_log/self.dt)))
        rows = []; iint = np.zeros(2)
        cmdL = cmdR = 0.0
        slew = 7.7*self.dt        # S-U400: 0.13 s / 60 deg -> 7.7 rad/s
        for step in range(n + 1):
            t = step*self.dt
            s = self.state()
            try:
                u = float(np.clip(u_func(t, s), -1, 1))
            except TypeError:
                u = float(np.clip(u_func(t), -1, 1))
            st = P.steering_state(u)
            for idx, target in ((0, st["theta_l"]), (1, st["theta_r"])):
                cur = cmdL if idx == 0 else cmdR
                delta = max(-slew, min(slew, target - cur))
                cur += delta
                if idx == 0: cmdL = cur
                else: cmdR = cur
                self.data.ctrl[self.act("steer_FL" if idx == 0 else "steer_FR")] = cur
            v_t = max(0.0, float(v_target_func(t)))
            R = st["turn_radius"]
            if R is None:
                vL, vR = v_t, v_t
            elif u >= 0:
                vL = v_t*(R - P.HALF_TRACK/1000.0)/R
                vR = v_t*(R + P.HALF_TRACK/1000.0)/R
            else:
                vL = v_t*(R + P.HALF_TRACK/1000.0)/R
                vR = v_t*(R - P.HALF_TRACK/1000.0)/R
            wL_t, wR_t = vL/WHEEL_R, vR/WHEEL_R
            eL, eR = wL_t - s["wRL"], wR_t - s["wRR"]
            iint[0] = np.clip(iint[0] + eL*self.dt, -4, 4)
            iint[1] = np.clip(iint[1] + eR*self.dt, -4, 4)
            tqL = np.clip(KP_SPEED*eL + KI_SPEED*iint[0], -MAX_TORQUE, MAX_TORQUE)
            tqR = np.clip(KP_SPEED*eR + KI_SPEED*iint[1], -MAX_TORQUE, MAX_TORQUE)
            self.data.ctrl[self.act("drive_RL")] = tqL
            self.data.ctrl[self.act("drive_RR")] = tqR
            if step % log_every == 0:
                row = {"t": t, "u": u, "v_target": v_t, "tqL": tqL, "tqR": tqR,
                       "R_cmd": R if R is not None else 0.0}
                row.update(s)
                rows.append(row)
            if step < n:
                mujoco.mj_step(self.model, self.data)
                if not np.isfinite(self.data.qpos).all() or abs(self.data.qpos[0]) > 100:
                    print("WARNING: simulation diverged at", t); break
        return rows


def run_all():
    sim = CarSim()
    with open(os.path.join(OUT, "c_car.xml"), "w") as f:
        f.write(sim.xml)
    result = {}
    # Scenario 1: acceleration 0 -> 2.0 m/s then braking
    sim.reset(); T1 = 6.0
    def uA(t): return 0.0
    def vA(t):
        if t < 2.5: return min(2.0, 1.4*t)
        if t < 4.0: return 2.0
        return 0.0
    rowsA = sim.run(T1, uA, vA)
    t_2 = next((r["t"] for r in rowsA if r["vlong"] >= 1.99), None)
    i_b = next((i for i, r in enumerate(rowsA) if r["t"] >= 4.0), 0)
    x_b = rowsA[i_b]["x"]
    stop_row = next((r for r in rowsA[i_b:] if abs(r["vlong"]) < 0.05), None)
    result["accel_brake"] = {
        "t_0_to_2ms": t_2, "v_max": max(r["vlong"] for r in rowsA),
        "brake_stop_dist_m": (stop_row["x"] - x_b) if stop_row else None,
        "brake_time_s": (stop_row["t"] - 4.0) if stop_row else None,
        "max_pitch_deg": float(np.degrees(max(abs(r["pitch"]) for r in rowsA)))}
    # Scenario 2: constant-radius left turn u=0.7, v=1.5 m/s
    sim.reset(); T2 = 7.0
    def uB(t): return 0.0 if t < 1.5 else (0.7*min(1.0, (t - 1.5)/0.5))
    def vB(t): return min(1.5, 1.5*t) if t < 1.0 else 1.5
    rowsB = sim.run(T2, uB, vB)
    win = [r for r in rowsB if 5.3 <= r["t"] <= 6.8]
    wavg = float(np.mean([r["wz"] for r in win])); vavg = float(np.mean([r["vlong"] for r in win]))
    R_act = vavg/abs(wavg) if abs(wavg) > 1e-3 else None
    st07 = P.steering_state(0.7)
    result["constant_turn"] = {
        "u": 0.7, "v_target": 1.5,
        "kinematic_R_mm": st07["turn_radius"],
        "kinematic_inner_deg": float(np.degrees(st07["inner"])),
        "kinematic_outer_deg": float(np.degrees(st07["outer"])),
        "yaw_rate_ss_rad_s": wavg, "v_ss_m_s": vavg,
        "radius_actual_mm": (R_act*1000 if R_act else None),
        "lat_accel_ss_m_s2": vavg*abs(wavg),
        "vlat_ss": float(np.mean([r["vlat"] for r in win])),
        "roll_ss_deg": float(np.degrees(np.mean([r["roll"] for r in win]))),
        "max_roll_deg": float(np.degrees(max(abs(r["roll"]) for r in rowsB))),
        "max_lat_accel": float(max(abs(r["vlong"]*r["wz"]) for r in rowsB))}
    # Scenario 3: closed-loop slalom
    sim.reset(); T3 = 6.5
    A, LAM = 0.30, 4.0; K = 2*math.pi/LAM; x0_ref = [None]
    def uC(t, s):
        if t < 1.4:
            x0_ref[0] = s["x"]; return 0.0
        if x0_ref[0] is None: x0_ref[0] = s["x"]
        xr = s["x"] - x0_ref[0]
        y_ref = A*math.sin(K*xr); yaw_ref = math.atan(A*K*math.cos(K*xr))
        eh = (yaw_ref - s["yaw"] + math.pi) % (2*math.pi) - math.pi
        ey = y_ref - s["y"]
        v = max(0.6, s["vlong"])
        dydx = A*K*math.cos(K*xr); d2 = -A*K*K*math.sin(K*xr)
        kappa = d2/(1.0 + dydx**2)**1.5
        delta = math.atan(P.WHEELBASE/1000.0*kappa) + eh + math.atan(3.0*ey/v)
        ramp = min(1.0, (t - 1.4)/0.5)
        return max(-1.0, min(1.0, ramp*delta/math.radians(P.MAX_INNER_DEG)))
    def vC(t): return min(1.5, 1.5*t) if t < 1.0 else 1.5
    rowsC = sim.run(T3, uC, vC)
    x0_val = next(r["x"] for r in rowsC if r["t"] >= 1.4)
    for r in rowsC:
        r["y_ref"] = A*math.sin(K*(r["x"] - x0_val))
    track = [abs(r["y"] - r["y_ref"]) for r in rowsC if r["t"] >= 1.4]
    result["slalom"] = {
        "v_target": 1.5, "ref_amplitude_m": A, "ref_wavelength_m": LAM,
        "controller": "delta = atan(L*kappa_ref) + heading_err + atan(3.0*lat_err/v)",
        "max_lateral_y_m": max(abs(r["y"]) for r in rowsC),
        "max_tracking_error_m": float(max(track)),
        "final_y_m": rowsC[-1]["y"], "final_y_ref_m": rowsC[-1]["y_ref"],
        "max_roll_deg": float(np.degrees(max(abs(r["roll"]) for r in rowsC))),
        "max_lat_accel_m_s2": float(max(abs(r["vlong"]*r["wz"]) for r in rowsC))}
    result["model"] = {
        "total_mass_kg": float(sim.model.body_mass.sum()), "chassis_kg": M_CHASSIS,
        "wheel_kg": [M_WHEEL_F, M_WHEEL_F, M_WHEEL_R, M_WHEEL_R],
        "cg_z_m": CG_Z, "cg_x_m": CG_X, "wheelbase_m": P.WHEELBASE/1000,
        "front_track_m": P.TRACK/1000, "rear_track_m": P.TRACK/1000,
        "tire_radius_m": WHEEL_R, "friction": FLOOR_FRICTION,
        "max_rear_torque_Nm": MAX_TORQUE, "gear_ratio": f"{P.SPUR_TEETH}:{P.PINION_TEETH} ({P.SPUR_TEETH/P.PINION_TEETH:.2f}:1)",
        "timestep_s": sim.dt,
        "suspension": "front kingpin coil springs (k=1800 N/m, c=18, +-4.5 mm); rigid rear pod + 4 mm equivalent tyre compliance"}
    return rowsA, rowsB, rowsC, result, sim


def write_csv(name, rows):
    if not rows: return
    with open(os.path.join(OUT, name), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader()
        for r in rows: w.writerow(r)


def draw_car(ax, x, y, yaw, u, alpha=0.3, color="#2f6db3"):
    c, s = math.cos(yaw), math.sin(yaw)
    def tf(lx, ly): return (x + lx*c - ly*s, y + lx*s + ly*c)
    plate = [tf(-0.10, -0.06), tf(0.10, -0.06), tf(0.10, 0.06), tf(-0.10, 0.06)]
    ax.add_patch(Polygon(plate, closed=True, fc=color, ec="none", alpha=alpha))
    st = P.steering_state(u)
    wheels = [(P.X_FRONT/1000, P.HALF_TRACK/1000, st["theta_l"], True),
              (P.X_FRONT/1000, -P.HALF_TRACK/1000, st["theta_r"], True),
              (P.X_REAR/1000, P.HALF_TRACK/1000, 0.0, False),
              (P.X_REAR/1000, -P.HALF_TRACK/1000, 0.0, False)]
    for wx, wy, th, front in wheels:
        if front:
            kx, ky = P.X_KINGPIN/1000, (P.Y_KINGPIN/1000)*(1 if wy > 0 else -1)
            dx, dy = (P.X_FRONT - P.X_KINGPIN)/1000, (P.HALF_TRACK - P.Y_KINGPIN)/1000*(1 if wy > 0 else -1)
            cc, ss = math.cos(th), math.sin(th)
            wx, wy = kx + dx*cc - dy*ss, ky + dx*ss + dy*cc
        hx, hy = WHEEL_R, WHEEL_HALF_W
        pts = []
        for lx, ly in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)):
            cc, ss = math.cos(th), math.sin(th)
            pts.append(tf(wx + lx*cc - ly*ss, wy + lx*ss + ly*cc))
        ax.add_patch(Polygon(pts, closed=True, fc="#22252a", ec="none", alpha=0.75, zorder=3))


def plot_results(rowsA, rowsB, rowsC, res):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    us = np.linspace(-1, 1, 201); sts = [P.steering_state(u) for u in us]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6.2), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    a1.plot(us, [np.degrees(s["inner"]) for s in sts], 'b', lw=2.2, label="inner wheel")
    a1.plot(us, [np.degrees(s["outer"]) for s in sts], 'orange', lw=2.2, label="outer wheel")
    a1.plot(us, [np.degrees(s["ideal_outer"]) for s in sts], 'k--', lw=1.2, label="ideal Ackermann outer")
    a1.set_ylabel("steering angle [deg]"); a1.set_title("Boshi C1 reconstructed linkage steering (u>0 left)")
    a1.legend(loc="upper left", fontsize=9)
    a2.plot(us, [np.degrees(s["outer_error"]) for s in sts], color="#b13d9c", lw=2)
    a2.axhline(0, color="k", lw=0.7); a2.set_xlabel("u (+1 = full left)"); a2.set_ylabel("outer error [deg]")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "steering_ackermann.png"), dpi=160); plt.close(fig)

    t = [r["t"] for r in rowsA]; v = [r["vlong"] for r in rowsA]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.2, 6.0), sharex=True)
    a1.plot(t, v, 'b', lw=2); a1.axhline(2.0, color="gray", ls="--", lw=0.8)
    a1.set_ylabel("vehicle speed [m/s]"); a1.set_title("Straight-line acceleration 0->2 m/s then braking")
    a2.plot(t, [r["tqL"] for r in rowsA], color="#1f77b4", label="rear-left torque", lw=2.4)
    a2.plot(t, [r["tqR"] for r in rowsA], color="#ff7f0e", label="rear-right torque", lw=1.4, ls="--")
    a2.set_xlabel("time [s]"); a2.set_ylabel("motor torque [N.m]"); a2.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "dynamics_accel_brake.png"), dpi=160); plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(12.5, 5.2))
    ax = axs[0]
    ax.plot([r["x"] for r in rowsB], [r["y"] for r in rowsB], 'b', lw=2)
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        i = min(len(rowsB)-1, int(frac*(len(rowsB)-1)))
        r = rowsB[i]; draw_car(ax, r["x"], r["y"], r["yaw"], r["u"], alpha=0.25)
    ax.set_aspect("equal", "box"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title("Constant-radius left turn (v=1.5 m/s, u=0.7)")
    ax = axs[1]; t = [r["t"] for r in rowsB]
    ax.plot(t, np.degrees(np.unwrap([r["yaw"] for r in rowsB])), lw=1.8, label="yaw angle [deg]")
    ax2 = ax.twinx()
    ax2.plot(t, [r["vlong"]*r["wz"] for r in rowsB], color="orange", lw=1.6)
    ax.set_xlabel("time [s]"); ax.set_ylabel("yaw angle [deg]"); ax2.set_ylabel("lateral accel [m/s²]", color="orange")
    ax.set_title("Yaw response / lateral acceleration"); ax2.grid(False)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "dynamics_constant_turn.png"), dpi=160); plt.close(fig)

    fig, (ax, axr) = plt.subplots(2, 1, figsize=(9.6, 9.0), gridspec_kw={"height_ratios": [1.25, 1.0]})
    ax.plot([r["x"] for r in rowsC], [r["y_ref"] for r in rowsC], '--', color="0.55", lw=1.6, label="reference path")
    ax.plot([r["x"] for r in rowsC], [r["y"] for r in rowsC], 'darkorange', lw=2.2, label="simulated path")
    for frac in np.linspace(0, 1, 7):
        i = min(len(rowsC)-1, int(frac*(len(rowsC)-1)))
        r = rowsC[i]; draw_car(ax, r["x"], r["y"], r["yaw"], r["u"], alpha=0.22, color="darkorange")
    ax.set_aspect("equal", "box"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_ylim(-1.45, 1.45)
    ax.set_title(f"Closed-loop slalom: y_ref={res['slalom']['ref_amplitude_m']} sin(2pi s/{res['slalom']['ref_wavelength_m']}), v=1.5 m/s")
    ax.legend(loc="upper left", fontsize=8)
    t = [r["t"] for r in rowsC]
    axr.plot(t, [np.degrees(r["roll"]) for r in rowsC], 'purple', lw=1.6)
    axr.set_xlabel("time [s]"); axr.set_ylabel("roll [deg]", color="purple")
    ax2 = axr.twinx()
    ax2.plot(t, [r["vlong"]*r["wz"] for r in rowsC], color="teal", lw=1.5)
    ax2.set_ylabel("lateral accel [m/s²]", color="teal"); ax2.grid(False)
    axr.set_title("Slalom roll and lateral acceleration")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "dynamics_slalom.png"), dpi=160); plt.close(fig)


def make_gif(rows, name="dynamics_slalom.gif", dt_frame=0.06):
    from matplotlib.animation import FuncAnimation, PillowWriter
    sub = rows[::max(1, int(round(dt_frame/0.02)))]
    xs = [r["x"] for r in rows]; ys = [r["y"] for r in rows]; pad = 0.2
    fig, ax = plt.subplots(figsize=(6.2, 4.8))
    def upd(i):
        ax.clear(); r = sub[i]
        ax.plot(xs, ys, color="#bbbbbb", lw=1.0)
        draw_car(ax, r["x"], r["y"], r["yaw"], r["u"], alpha=0.7, color="#2f6db3")
        ax.set_xlim(min(xs)-pad, max(xs)+pad); ax.set_ylim(min(ys)-pad, max(ys)+pad)
        ax.set_aspect("equal", "box"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.grid(True, alpha=0.3)
        ax.set_title(f"Boshi C1 slalom  t={r['t']:.2f}s  v={r['vlong']:.2f} m/s  u={r['u']:+.2f}")
    anim = FuncAnimation(fig, upd, frames=len(sub), interval=60)
    anim.save(os.path.join(OUT, name), writer=PillowWriter(fps=16)); plt.close(fig)


def main():
    rowsA, rowsB, rowsC, res, sim = run_all()
    write_csv("trace_accel_brake.csv", rowsA); write_csv("trace_constant_turn.csv", rowsB); write_csv("trace_slalom.csv", rowsC)
    with open(os.path.join(OUT, "dynamics_summary.json"), "w") as f:
        json.dump(res, f, indent=2)
    plot_results(rowsA, rowsB, rowsC, res)
    try:
        make_gif(rowsC)
    except Exception as e:
        print("GIF failed:", e)
    print(json.dumps(res, indent=2))
    print("Done. Outputs in", OUT)


if __name__ == "__main__":
    main()
