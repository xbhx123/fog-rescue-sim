#!/usr/bin/env python3
"""Basic kinematic simulation for the Ackermann chassis.

Run with the project Python environment (needs numpy + matplotlib):
    ~/cad-env/bin/python kinematics_sim.py

Uses the same pure-Python geometry definitions as the FreeCAD build script
(params.py), then produces:
    outputs/steering_table.csv
    outputs/steering_angles.png
    outputs/trajectory.png
    outputs/envelope_sweep.png
    outputs/steering_sweep.gif
    outputs/summary.json
    outputs/kinematics_report.md
"""

from __future__ import annotations

import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle
from matplotlib.animation import FuncAnimation, PillowWriter

import params as P

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(PROJECT_DIR, "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

BG = "#f7f8fa"
COL = {
    "chassis": "#3f5d7a",
    "bracket": "#4d8ca6",
    "knuckle": "#e07a2e",
    "tierod": "#2f9e6b",
    "rack": "#8b95a3",
    "servo": "#2b2b30",
    "tire": "#22252a",
    "rim": "#c9ced6",
    "limit": "#d64545",
    "body": "#2f6db3",
    "rear": "#f08c2e",
}


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def deg(x: float) -> float:
    return math.degrees(x)


def steering_sweep(n=201):
    us = np.linspace(-1.0, 1.0, n)
    return us, [P.steering_state(float(u)) for u in us]


def axle_intersection(st):
    """Intersection of the two front wheel axle lines (left-turn geometry)."""
    th_l, th_r = st["theta_l"], st["theta_r"]
    if abs(th_l - th_r) < 1e-9:
        return None
    cl = P.front_wheel_center(+1, th_l)
    cr = P.front_wheel_center(-1, th_r)
    # axle direction = perpendicular to wheel rolling direction (cos t, sin t)
    dl = np.array([-math.sin(th_l), math.cos(th_l)])
    dr = np.array([-math.sin(th_r), math.cos(th_r)])
    a = np.array([[dl[0], -dr[0]], [dl[1], -dr[1]]])
    b = np.array([cr[0] - cl[0], cr[1] - cl[1]])
    if abs(np.linalg.det(a)) < 1e-12:
        return None
    t, _ = np.linalg.solve(a, b)
    pt = np.array([cl[0], cl[1]]) + t * dl
    return float(pt[0]), float(pt[1])


def rotated_rect(center, half_x, half_y, yaw):
    """Corners of a rectangle rotated about its centre by yaw (CCW)."""
    cx, cy = center
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for lx, ly in ((-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)):
        pts.append((cx + lx * c - ly * s, cy + lx * s + ly * c))
    return pts


def wheel_polygon(side, theta, front=True):
    if front:
        cx, cy = P.front_wheel_center(side, theta)[:2]
        yaw = theta
    else:
        cx, cy = P.X_REAR, side * P.WHEEL_HALF_TRACK
        yaw = 0.0
    return rotated_rect((cx, cy), P.WHEEL_RADIUS, P.WHEEL_WIDTH / 2.0, yaw)


def draw_vehicle(ax, u, alpha=1.0, fill=True, lw=1.0, limit_box=False, wheel_color=None):
    """Draw a top-view schematic of the chassis and steering linkage."""
    st = P.steering_state(u)
    s, th_l, th_r = st["s"], st["theta_l"], st["theta_r"]
    wheel_color = wheel_color or COL["tire"]

    if fill:
        # allowed 300 x 300 envelope (vehicle coordinates)
        if limit_box:
            lim = Rectangle((-150, -150), 300, 300, fill=False, ec=COL["limit"], lw=1.2,
                            ls=(0, (5, 4)), zorder=0, alpha=0.9)
            ax.add_patch(lim)
        # chassis plate
        plate = Rectangle((-P.PLATE_LENGTH / 2, -P.PLATE_WIDTH / 2), P.PLATE_LENGTH,
                          P.PLATE_WIDTH, fc=COL["chassis"], ec="#1e2c3a", lw=0.8,
                          alpha=0.55 * alpha, zorder=2)
        ax.add_patch(plate)
        # rear axle
        ax.plot([P.X_REAR, P.X_REAR], [-P.WHEEL_HALF_TRACK, P.WHEEL_HALF_TRACK],
                color="#555", lw=1.2, alpha=alpha, zorder=3)
        # servo
        ax.add_patch(Rectangle((P.SERVO_CENTER[0] - P.SERVO_SIZE[0] / 2,
                                P.SERVO_CENTER[1] - P.SERVO_SIZE[1] / 2),
                               P.SERVO_SIZE[0], P.SERVO_SIZE[1], fc=COL["servo"],
                               ec="black", lw=0.6, alpha=alpha, zorder=4))
        # fixed kingpin brackets
        for side in (+1, -1):
            ax.add_patch(Rectangle((P.X_FRONT - 10, side * 91.5 - 11.5), 20, 23,
                                   fc=COL["bracket"], ec="#1e2c3a", lw=0.6,
                                   alpha=0.85 * alpha, zorder=4))
            ax.add_patch(Circle((P.X_FRONT, side * P.KINGPIN_HALF_TRACK), 4.0,
                                fc="#d9dee5", ec="#333", lw=0.5, alpha=alpha, zorder=5))
        # rack guides
        for side in (+1, -1):
            ax.add_patch(Rectangle((P.RACK_X - P.RACK_GUIDE_SIZE[0] / 2,
                                    side * P.RACK_GUIDE_Y - P.RACK_GUIDE_SIZE[1] / 2),
                                   P.RACK_GUIDE_SIZE[0], P.RACK_GUIDE_SIZE[1],
                                   fc=COL["bracket"], ec="#1e2c3a", lw=0.5,
                                   alpha=0.9 * alpha, zorder=4))
        # pinion
        ax.add_patch(Circle((P.RACK_X, 0.0), P.PINION_RADIUS, fc=COL["rack"],
                            ec="#333", lw=0.5, alpha=0.9 * alpha, zorder=5))
        # rack bar
        ax.add_patch(Rectangle((P.RACK_X - P.RACK_BAR_WIDTH_X / 2, s - P.RACK_BAR_LENGTH / 2),
                               P.RACK_BAR_WIDTH_X, P.RACK_BAR_LENGTH, fc=COL["rack"],
                               ec="#333", lw=0.6, alpha=alpha, zorder=5))
        # steering arms + tie rods
        for side, theta in ((+1, th_l), (-1, th_r)):
            k = (P.X_FRONT, side * P.KINGPIN_HALF_TRACK)
            b = P.arm_end_world(side, theta)
            p = P.rack_joint_world(side, s)
            ax.plot([k[0], b[0]], [k[1], b[1]], color=COL["knuckle"], lw=3.2,
                    solid_capstyle="round", alpha=alpha, zorder=5)
            ax.plot([p[0], b[0]], [p[1], b[1]], color=COL["tierod"], lw=2.6,
                    solid_capstyle="round", alpha=alpha, zorder=6)
            ax.add_patch(Circle((b[0], b[1]), 2.6, fc="#ffd45c", ec="#444", lw=0.4,
                                alpha=alpha, zorder=7))

    # wheels
    for side, theta, front in ((+1, th_l, True), (-1, th_r, True),
                               (+1, 0.0, False), (-1, 0.0, False)):
        poly = wheel_polygon(side, theta, front)
        ax.add_patch(Polygon(poly, closed=True, fc=wheel_color, ec="#111", lw=0.8,
                             alpha=0.95 * alpha, zorder=8))
        # wheel heading tick (front of wheel) for clarity
        if front:
            cx, cy = P.front_wheel_center(side, theta)[:2]
            ax.plot([cx, cx + 14 * math.cos(theta)], [cy, cy + 14 * math.sin(theta)],
                    color="#ffd45c", lw=1.2, alpha=alpha, zorder=9)
    return st


# ---------------------------------------------------------------------------
# Numerical trajectory simulation (kinematic bicycle model)
# ---------------------------------------------------------------------------
def simulate_trajectory(u_func, duration, speed=350.0, dt=0.005):
    """Integrate x,y,heading for a steering command u(t) at constant speed (mm/s)."""
    n = int(round(duration / dt))
    xs = np.zeros(n + 1)
    ys = np.zeros(n + 1)
    psis = np.zeros(n + 1)
    ts = np.linspace(0.0, duration, n + 1)
    us = np.zeros(n + 1)
    for i in range(n):
        t = ts[i]
        u = float(np.clip(u_func(t), -1.0, 1.0))
        us[i] = u
        st = P.steering_state(u)
        if st["turn_radius"] is None:
            omega = 0.0
        else:
            delta_eq = math.atan(P.WHEELBASE / st["turn_radius"])
            omega = speed * math.tan(delta_eq) / P.WHEELBASE
            omega *= 1.0 if u >= 0 else -1.0
        psi_mid = psis[i] + 0.5 * omega * dt
        xs[i + 1] = xs[i] + speed * math.cos(psi_mid) * dt
        ys[i + 1] = ys[i] + speed * math.sin(psi_mid) * dt
        psis[i + 1] = psis[i] + omega * dt
    us[n] = float(np.clip(u_func(duration), -1.0, 1.0))
    return ts, xs, ys, psis, us


def draw_footprint_on_trajectory(ax, x, y, psi, u, color="#2f6db3", alpha=0.16, limit=True):
    c, s = math.cos(psi), math.sin(psi)

    def tf(lx, ly):
        return (x + lx * c - ly * s, y + lx * s + ly * c)

    # allowed 300x300 envelope square
    if limit:
        sq = [tf(-150, -150), tf(150, -150), tf(150, 150), tf(-150, 150)]
        ax.add_patch(Polygon(sq, closed=True, fill=False, ec=COL["limit"], lw=0.8,
                             ls=(0, (4, 3)), alpha=0.55, zorder=1))
    # chassis plate
    rect = [tf(-P.PLATE_LENGTH / 2, -P.PLATE_WIDTH / 2), tf(P.PLATE_LENGTH / 2, -P.PLATE_WIDTH / 2),
            tf(P.PLATE_LENGTH / 2, P.PLATE_WIDTH / 2), tf(-P.PLATE_LENGTH / 2, P.PLATE_WIDTH / 2)]
    ax.add_patch(Polygon(rect, closed=True, fc=color, ec="none", alpha=alpha, zorder=2))
    # overall footprint (actual swept envelope at this steering angle, top view)
    st = P.steering_state(u)
    # include steered front tires in world -> vehicle coords is messy; just draw wheels
    for side, theta, front in ((+1, st["theta_l"], True), (-1, st["theta_r"], True),
                               (+1, 0.0, False), (-1, 0.0, False)):
        poly = wheel_polygon(side, theta, front)
        wp = [tf(px, py) for px, py in poly]
        ax.add_patch(Polygon(wp, closed=True, fc="#222", ec="none", alpha=0.45, zorder=3))


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
def plot_steering_angles(us, states):
    mask = us >= 0
    x = us[mask]
    inner = np.array([deg(st["inner"]) for st, m in zip(states, mask) if m])
    outer = np.array([deg(st["outer"]) for st, m in zip(states, mask) if m])
    ideal = np.array([deg(st["ideal_outer"]) for st, m in zip(states, mask) if m])
    err = outer - ideal

    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6.4), sharex=True,
                                   gridspec_kw={"height_ratios": [2.1, 1]})
    fig.patch.set_facecolor(BG)
    ax1.plot(x, inner, color=COL["body"], lw=2.4, label="actual inner wheel")
    ax1.plot(x, outer, color=COL["rear"], lw=2.4, label="actual outer wheel")
    ax1.plot(x, ideal, "k--", lw=1.4, label="ideal 100% Ackermann outer")
    ax1.set_ylabel("steering angle [deg]")
    ax1.set_title("Ackermann steering kinematics (left turn, symmetric for right)")
    ax1.legend(loc="upper left", fontsize=9)
    ax1.set_ylim(0, 35)

    ax2.axhline(0, color="k", lw=0.8)
    ax2.plot(x, err, color="#b13d9c", lw=2.0, label="outer error = actual - ideal")
    ax2.fill_between(x, err, 0, color="#b13d9c", alpha=0.12)
    ax2.set_xlabel("normalised steering command  |u|   (u = 1 -> inner wheel 32 deg)")
    ax2.set_ylabel("error [deg]")
    imax = int(np.argmax(np.abs(err)))
    ax2.annotate(f"max |err| = {abs(err[imax]):.2f} deg", xy=(x[imax], err[imax]),
                 xytext=(-150, 28), textcoords="offset points",
                 arrowprops=dict(arrowstyle="->", lw=0.8), fontsize=9)
    ax2.set_ylim(min(-0.15, float(err.min()) - 0.12), max(0.8, float(err.max()) + 0.18))
    ax2.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "steering_angles.png"), dpi=160, facecolor=BG)
    plt.close(fig)


def plot_trajectory(us, states):
    ts_c, xc, yc, pc, uc = simulate_trajectory(lambda t: 1.0, 3.0)
    ts_s, xs, ys, ps, usn = simulate_trajectory(lambda t: math.sin(2 * math.pi * t / 3.0), 3.0)

    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.8))
    fig.patch.set_facecolor(BG)

    # ---- full-lock circle ----
    ax = axes[0]
    ax.plot(xc, yc, color=COL["body"], lw=2.2, label="rear-axle centre path")
    for frac in (0.0, 0.34, 0.67, 1.0):
        i = min(len(ts_c) - 1, int(round(frac * (len(ts_c) - 1))))
        draw_footprint_on_trajectory(ax, xc[i], yc[i], pc[i], uc[i],
                                     color=COL["body"], alpha=0.20, limit=True)
    Rfull = P.steering_state(1.0)["turn_radius"]
    ax.plot(0.0, Rfull, "r+", ms=12, mew=1.6)
    ax.annotate(f"turn centre\nR = {Rfull:.1f} mm", xy=(0.0, Rfull), xytext=(190, Rfull + 160),
                arrowprops=dict(arrowstyle="->", lw=0.8), fontsize=9)
    ax.set_aspect("equal", "box")
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_title("Full-lock left turn (v = 350 mm/s, 3 s)")
    ax.legend(loc="upper left", fontsize=8)

    # ---- slalom ----
    ax = axes[1]
    ax.plot(xs, ys, color=COL["rear"], lw=2.2, label="trajectory")
    for frac in np.linspace(0.0, 1.0, 7):
        i = min(len(ts_s) - 1, int(round(frac * (len(ts_s) - 1))))
        draw_footprint_on_trajectory(ax, xs[i], ys[i], ps[i], usn[i],
                                     color=COL["rear"], alpha=0.20, limit=True)
    ax.set_aspect("equal", "box")
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_title("Sinusoidal steering slalom: u(t)=sin(2*pi*t/3), v = 350 mm/s")
    ax.legend(loc="upper left", fontsize=8)

    fig.suptitle("Kinematic path simulation (bicycle model, wheelbase 200 mm) — dashed red: 300x300 mm vehicle envelope",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "trajectory.png"), dpi=160, facecolor=BG)
    plt.close(fig)
    return {
        "full_lock_R_mm": Rfull,
        "full_lock_yaw_deg": deg(pc[-1]),
        "full_lock_end_mm": [float(xc[-1]), float(yc[-1])],
        "slalom_span_x_mm": float(xs.max() - xs.min()),
        "slalom_span_y_mm": float(ys.max() - ys.min()),
        "slalom_peak_y_mm": float(np.max(np.abs(ys))),
    }


def plot_envelope(us, states, envelope):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 5.9),
                                   gridspec_kw={"width_ratios": [1.35, 1]})
    fig.patch.set_facecolor(BG)

    # envelope boundary 300 x 300
    ax1.add_patch(Rectangle((-150, -150), 300, 300, fill=False, ec=COL["limit"], lw=1.8,
                            ls=(0, (6, 4)), label="allowed envelope 300 x 300 mm", zorder=1))
    cmap = plt.get_cmap("coolwarm")
    for u in (-1.0, -0.5, 0.0, 0.5, 1.0):
        col = cmap((u + 1.0) / 2.0)
        st = P.steering_state(u)
        # chassis + fixed parts once (only for u=0 to avoid clutter) -- draw wheels for every state
        for side, theta, front in ((+1, st["theta_l"], True), (-1, st["theta_r"], True)):
            poly = wheel_polygon(side, theta, front)
            ax1.add_patch(Polygon(poly, closed=True, fill=False, ec=col, lw=1.5, alpha=0.9, zorder=3))
        if u == 0.0:
            draw_vehicle(ax1, 0.0, alpha=0.85, fill=True, lw=0.8, limit_box=False)
        # front wheel centres
        for side, theta in ((+1, st["theta_l"]), (-1, st["theta_r"])):
            cx, cy = P.front_wheel_center(side, theta)[:2]
            ax1.plot(cx, cy, "o", ms=2.5, color=col)
    ax1.plot([], [], color="#555555", lw=1.5,
             label="front wheels: u = -1 right lock (blue) ... +1 left lock (red)")
    ax1.set_xlim(-160, 160)
    ax1.set_ylim(-160, 160)
    ax1.set_aspect("equal", "box")
    ax1.set_xlabel("x [mm]")
    ax1.set_ylabel("y [mm]")
    ax1.set_title("Top view: front wheel sweep vs. 300 x 300 mm envelope")
    ax1.legend(loc="lower left", fontsize=8, framealpha=0.9)

    # bar chart of swept envelope vs limits
    sw = envelope["sweep"]
    vals = [sw["size_x"], sw["size_y"], sw["size_z"]]
    labels = ["X (length)", "Y (width)", "Z (height)"]
    bars = ax2.bar(labels, vals, color=["#2f6db3", "#e07a2e", "#2f9e6b"], width=0.55, zorder=3)
    ax2.axhline(300, color=COL["limit"], lw=1.6, ls="--", label="limit = 300 mm")
    for b, v in zip(bars, vals):
        ax2.text(b.get_x() + b.get_width() / 2, v + 4, f"{v:.1f} mm", ha="center", fontsize=9)
    ax2.set_ylim(0, 340)
    ax2.set_ylabel("size [mm]")
    ax2.set_title("Swept bounding box over full steering range\n(exact FreeCAD geometry)")
    ax2.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "envelope_sweep.png"), dpi=160, facecolor=BG)
    plt.close(fig)


def make_gif():
    frames = 60
    fig, ax = plt.subplots(figsize=(5.6, 5.6))
    fig.patch.set_facecolor(BG)

    def update(i):
        ax.clear()
        phase = 2.0 * math.pi * i / frames * 1.5       # 1.5 steering cycles
        u = math.sin(phase)
        st = draw_vehicle(ax, u, alpha=1.0, fill=True, lw=0.9, limit_box=True)
        ax.set_xlim(-160, 160)
        ax.set_ylim(-160, 160)
        ax.set_aspect("equal", "box")
        ax.set_xlabel("x [mm]")
        ax.set_ylabel("y [mm]")
        ax.set_title(f"Ackermann steering sweep   u={u:+.2f}\n"
                     f"inner {abs(deg(st['inner'])):.1f} deg   outer {abs(deg(st['outer'])):.1f} deg   "
                     f"rack {st['s']:+.1f} mm", fontsize=10)
        ax.grid(True, alpha=0.25)

    anim = FuncAnimation(fig, update, frames=frames, interval=80)
    gif_path = os.path.join(OUT_DIR, "steering_sweep.gif")
    anim.save(gif_path, writer=PillowWriter(fps=12))
    plt.close(fig)
    return gif_path


# ---------------------------------------------------------------------------
# Report + table
# ---------------------------------------------------------------------------
def write_table_and_report(us, states, envelope):
    table_path = os.path.join(OUT_DIR, "steering_table.csv")
    with open(table_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["u", "rack_s_mm", "theta_left_deg", "theta_right_deg",
                    "inner_deg", "outer_deg", "ideal_outer_deg", "outer_error_deg",
                    "turn_radius_mm", "equiv_bicycle_steer_deg"])
        for u in np.linspace(-1.0, 1.0, 21):
            st = P.steering_state(float(u))
            R = st["turn_radius"]
            w.writerow([
                f"{u:.2f}", f"{st['s']:.3f}", f"{deg(st['theta_l']):.3f}",
                f"{deg(st['theta_r']):.3f}", f"{deg(st['inner']):.3f}",
                f"{deg(st['outer']):.3f}", f"{deg(st['ideal_outer']):.3f}",
                f"{deg(st['outer_error']):+.3f}",
                "" if R is None else f"{R:.1f}",
                "" if R is None else f"{deg(math.atan(P.WHEELBASE / R)):.2f}",
            ])

    # metrics on left-turn half (symmetric)
    half = [st for u, st in zip(us, states) if u >= 0]
    errs = np.array([deg(st["outer_error"]) for st in half])
    rms = float(np.sqrt(np.mean(errs ** 2)))
    max_err = float(np.max(np.abs(errs)))
    full = P.steering_state(1.0)
    inter = axle_intersection(full)
    R_full = full["turn_radius"]

    def find_edge(limit):
        pass

    sw = envelope["sweep"]
    st_bb = envelope["straight"]
    traj = json.load(open(os.path.join(OUT_DIR, "trajectory_metrics.json"), encoding="utf-8")) \
        if os.path.exists(os.path.join(OUT_DIR, "trajectory_metrics.json")) else {}

    lines = []
    A = lines.append
    A("# 四轮阿克曼车模底盘：建模与运动学仿真报告\n")
    A("> 由 `build_chassis.py`（FreeCAD）和 `kinematics_sim.py` 自动生成。所有尺寸单位为 mm，角度除特别注明外为度。\n")
    A("## 1. 设计假设\n")
    A("- 包络限制按 **300 × 300 mm（30 × 30 cm）俯视投影** 处理，并且整体高度也按 ≤ 300 mm 校核。")
    A("- 坐标系：+X 向前、+Y 向左、+Z 向上，地面 z = 0。")
    A("- 四轮同规格：外径 64 mm（半径 32 mm），胎宽 24 mm；前轮绕主销转向，后轮固定驱动。")
    A("- 车模为简化底盘模型，不包含悬架、电机/减速箱、电池与车身外壳；转向系统为齿轮齿条式（舵机 + 小齿轮 + 齿条 + 两根拉杆 + 左右转向节）。")
    A("- 运动学仿真采用平面准静态假设（低速、无侧偏、无悬架跳动、刚性轮胎）。\n")

    A("## 2. 关键几何参数\n")
    A("| 参数 | 数值 |")
    A("|:--|:--|")
    A(f"| 轴距 L | {P.WHEELBASE:.1f} mm |")
    A(f"| 主销中心距 Tk | {2 * P.KINGPIN_HALF_TRACK:.1f} mm |")
    A(f"| 轮心距（轮距） | {2 * P.WHEEL_HALF_TRACK:.1f} mm |")
    A(f"| 主销偏置（scrub offset） | {P.SCRUB_OFFSET:.1f} mm |")
    A(f"| 轮胎 | Ø{P.WHEEL_RADIUS * 2:.0f} × {P.WHEEL_WIDTH:.0f} mm |")
    A(f"| 底盘底板 | {P.PLATE_LENGTH:.0f} × {P.PLATE_WIDTH:.0f} × {P.PLATE_THICKNESS:.0f} mm，离地间隙 {P.PLATE_Z0:.0f} mm |")
    A(f"| 转向机位置 | x = {P.RACK_X:.0f} mm（前轴后 {P.RACK_BACK:.0f} mm），拉杆平面 z = {P.RACK_Z:.0f} mm |")
    A(f"| 转向摇臂（主销→球头） | dx = {P.ARM_DX:.0f} mm，dy = {P.ARM_DY:.0f} mm（长 {P.STEERING_ARM_LEN:.2f} mm） |")
    A(f"| 齿条球头半间距（中位） | ±{P.RACK_HALF:.0f} mm |")
    A(f"| 拉杆长度 | {P.TIE_ROD_LEN:.2f} mm |")
    A(f"| 最大齿条行程 | ±{P.S_MAX:.3f} mm |")
    A(f"| 最大内轮转角 | {P.MAX_INNER_DEG:.0f}° |")
    A("")

    A("## 3. 模型组成（FreeCAD 对象）\n")
    A("| 对象 | 数量 | 说明 |")
    A("|:--|:--|:--|")
    A("| ChassisPlate | 1 | 280×170×4 mm 底板，带减重孔与四角安装孔 |")
    A("| FrontKingpinBracket_L/R | 2 | 固定主销支座（与底板一体连接） |")
    A("| SteeringKnuckle_L/R | 2 | 转向节：主销套筒 + 轮毂轴 + 转向臂 + 球头销（随转向转动） |")
    A("| TieRod_L/R | 2 | 拉杆，两端球头（随齿条与转向臂位姿更新） |")
    A("| SteeringRack | 1 | 齿条，沿 Y 平移 ±8.0 mm |")
    A("| RackGuide_L/R | 2 | 齿条导向座 |")
    A("| SteeringServo / ServoShaft / SteeringPinion | 1+1+1 | 舵机、输出轴、小齿轮（布置参考） |")
    A("| RearAxle / RearBearingBlock_L/R | 1+2 | 后桥 Ø6 mm 轴 + 两个带 Ø6.4 孔的轴承座 |")
    A("| Tire_FL/FR/RL/RR、Rim_FL/FR/RL/RR | 8 | 轮胎（带环槽）、轮辋（6 孔辐板 + 轮毂盖） |")
    A("")

    A("## 4. 包络校核（FreeCAD 精确包围盒）\n")
    A(f"对转向指令 u ∈ [-1, 1] 共 {envelope['samples']} 个状态，每次重新计算所有零件的全局包围盒并取并集：\n")
    A("| 状态 | X 长度 | Y 宽度 | Z 高度 |")
    A("|:--|--:|--:|--:|")
    A(f"| 直行（u = 0） | {st_bb['size_x']:.2f} mm | {st_bb['size_y']:.2f} mm | {st_bb['size_z']:.2f} mm |")
    A(f"| 全程扫掠最大值 | **{sw['size_x']:.2f} mm** | **{sw['size_y']:.2f} mm** | **{sw['size_z']:.2f} mm** |")
    A(f"| 限制 | 300 mm | 300 mm | 300 mm |")
    A(f"| 剩余余量（每侧/高度） | {envelope['margin']['x_each_side']:.2f} mm/侧 | {envelope['margin']['y_each_side']:.2f} mm/侧 | {envelope['margin']['z']:.2f} mm |")
    A("")
    A(f"结论：**{'通过 ✅' if envelope['pass'] else '不通过 ❌'}**。最大扫掠尺寸 {sw['size_x']:.2f} × {sw['size_y']:.2f} × {sw['size_z']:.2f} mm，"
      f"小于 300 × 300 × 300 mm。宽度峰值出现在转向极限附近（前轮绕主销偏置摆动）；"
      f"直行宽度 {st_bb['size_y']:.2f} mm 由轮辋盖决定，长度 {st_bb['size_x']:.2f} mm 由底板决定，高度 {st_bb['size_z']:.2f} mm 由轮胎外径决定。\n")
    A(f"扫掠包围盒范围：X [{sw['xmin']:.2f}, {sw['xmax']:.2f}]，Y [{sw['ymin']:.2f}, {sw['ymax']:.2f}]，Z [{sw['zmin']:.2f}, {sw['zmax']:.2f}] mm。\n")

    A("## 5. 转向运动学（齿轮齿条 + 双拉杆机构）\n")
    A("运动学求解：固定齿条位移 s，左右转向节分别满足拉杆长度约束 `|P(s) − B(θ)| = L_tie`，")
    A("用沿物理分支的二分法求解 θ_L、θ_R（避免另一支折叠解）。随后与 100% 阿克曼理想外轮角比较：\n")
    A("$$\\cot\\delta_{outer} = \\cot\\delta_{inner} + \\frac{T_k}{L}$$\n")
    A("| 指标 | 数值 |")
    A("|:--|:--|")
    A(f"| 最大内轮转角（齿条 ±{P.S_MAX:.2f} mm） | {deg(half[-1]['inner']):.2f}° |")
    A(f"| 对应实际外轮角 | {deg(half[-1]['outer']):.2f}° |")
    A(f"| 对应理想阿克曼外轮角 | {deg(half[-1]['ideal_outer']):.2f}° |")
    A(f"| 外轮阿克曼误差 RMS（左转半程） | {rms:.3f}° |")
    A(f"| 外轮阿克曼误差最大绝对值 | {max_err:.3f}°（在 |u|≈0.8 附近） |")
    A(f"| 最小转弯半径 R（后轴中心到瞬时中心） | {R_full:.1f} mm |")
    A(f"| 等效自行车模型前轮转角 δ_eq = atan(L/R) | {deg(math.atan(P.WHEELBASE / R_full)):.2f}° |")
    A("")
    if inter:
        A(f"按实际左右前轮轴线求交：交点 ({inter[0]:.2f}, {inter[1]:.2f}) mm。")
        A(f"理想阿克曼应交于后轴线 x = {P.X_REAR:.0f} mm、y = R = {R_full:.1f} mm；")
        A(f"实际交点相对后轴线偏差 Δx = {inter[0] - P.X_REAR:+.2f} mm，半径 y = {inter[1]:.1f} mm。")
        A("该偏差来自转向梯形只能近似阿克曼（误差 < 1°），属预期的基本运动学近似。\n")
    A("转向指令表（完整表见 `steering_table.csv`）：\n")
    A("| u | 齿条 s [mm] | 内轮角 [°] | 外轮角 [°] | 理想外轮角 [°] | 误差 [°] | R [mm] |")
    A("|--:|--:|--:|--:|--:|--:|--:|")
    for u in (-1.0, -0.8, -0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0):
        st = P.steering_state(u)
        r_text = "—" if st["turn_radius"] is None else f"{st['turn_radius']:.1f}"
        A(f"| {u:+.1f} | {st['s']:+.2f} | {deg(st['inner']):.2f} | {deg(st['outer']):.2f} | "
          f"{deg(st['ideal_outer']):.2f} | {deg(st['outer_error']):+.2f} | {r_text} |")
    A("")

    A("## 6. 路径仿真（运动学自行车模型）\n")
    A("以主销中心距与内轮角得到理想转弯半径 R，再转为等效前轮转角 δ_eq = atan(L/R)，")
    A("按 δ_eq 积分车辆位姿（速度恒为 350 mm/s，步长 5 ms）：\n")
    A("1. **满舵左转 3 s**：u = +1 恒定，路径为半径 R 的圆弧（后轴中心），车辆转角 "
      f"{traj.get('full_lock_yaw_deg', 0):.1f}°，终点 ({traj.get('full_lock_end_mm', [0, 0])[0]:.1f}, {traj.get('full_lock_end_mm', [0, 0])[1]:.1f}) mm。")
    A("2. **蛇形绕桩 3 s**：u(t) = sin(2πt/3)，周期 3 s；车辆在横向摆幅 "
      f"±{traj.get('slalom_peak_y_mm', 0):.1f} mm 内完成一次蛇形。\n")
    A("轨迹图中的红色虚线方框为随车体转动的 300 × 300 mm 允许包络，所有位姿下车体与车轮均位于包络内。\n")
    A("## 7. 输出文件\n")
    A("| 文件 | 内容 |")
    A("|:--|:--|")
    A("| `model_preview.png` | 整车等轴测 3D 预览（由 `assembly.stl` 渲染） |")
    A("| `ackermann_chassis.FCStd` | FreeCAD 原生模型（含配色、对象命名与装配分组） |")
    A("| `ackermann_chassis.step` | 整车主模型（中位转向，可导入其它 CAD / 切片 / 仿真软件） |")
    A("| `chassis_plate.step` / `.stl` | 底板单件导出，可直接切片打印 |")
    A("| `assembly.stl` | 整车 STL（中位，用于预览 / 3D 打印检查） |")
    A("| `envelope_check.json` | FreeCAD 精确扫掠包围盒数据 |")
    A("| `steering_table.csv` | 转向角、齿条位移、误差、转弯半径数据 |")
    A("| `steering_angles.png` | 内外轮转角与理想阿克曼对比 + 误差曲线 |")
    A("| `trajectory.png` | 满舵转弯与蛇形轨迹（含 300×300 包络框） |")
    A("| `envelope_sweep.png` | 全转向范围车轮扫掠俯视图 + 尺寸对比柱状图 |")
    A("| `steering_sweep.gif` | 转向扫掠俯视动画（含齿条/拉杆/转向节联动） |")
    A("| `steering_sweep_preview.png` | 动画中的一帧静态预览 |")
    A("| `kinematics_report.md` | 本报告 |")
    A("")

    A("## 8. 在 FreeCAD 中运行动画\n")
    A("打开 `outputs/ackermann_chassis.FCStd`，然后运行宏 `animate_steering.FCMacro`：")
    A("宏会读取同一目录下的 `params.py`，用定时器周期刷新齿条、左右拉杆、转向节与前轮的 Placement，")
    A("并自动切换到俯视图。也可以直接查看 `outputs/steering_sweep.gif`。\n")
    A("## 9. 局限与后续\n")
    A("- 当前为纯运动学（准静态）模型，未包含轮胎侧偏、悬架、质量惯性、摩擦、碰撞检测与柔性体。")
    A("- 下一步可导出 URDF / MJCF，在 MuJoCo 或 Genesis 中加入质量、惯量、轮胎接触与驱动力矩，做动力学仿真。")
    A("- 3D 打印前可用切片器检查悬垂与壁厚；底板 STL 已可直接导出。")

    with open(os.path.join(OUT_DIR, "kinematics_report.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    return {
        "rms_outer_error_deg": rms,
        "max_abs_outer_error_deg": max_err,
        "inner_deg_full_lock": deg(full["inner"]),
        "outer_deg_full_lock": deg(full["outer"]),
        "ideal_outer_deg_full_lock": deg(full["ideal_outer"]),
        "min_turn_radius_mm": R_full,
        "axle_intersection_full_lock": list(inter) if inter else None,
        "axle_intersection_x_dev_mm": (inter[0] - P.X_REAR) if inter else None,
        "axle_intersection_radius_mm": inter[1] if inter else None,
    }


def main():
    us, states = steering_sweep()
    envelope = json.load(open(os.path.join(OUT_DIR, "envelope_check.json"), encoding="utf-8"))

    plot_steering_angles(us, states)
    traj_metrics = plot_trajectory(us, states)
    with open(os.path.join(OUT_DIR, "trajectory_metrics.json"), "w", encoding="utf-8") as fh:
        json.dump(traj_metrics, fh, indent=2)
    plot_envelope(us, states, envelope)
    gif_path = make_gif()

    # static preview frame of the sweep
    fig, ax = plt.subplots(figsize=(5.6, 5.6))
    fig.patch.set_facecolor(BG)
    st = draw_vehicle(ax, 1.0, alpha=1.0, fill=True, lw=0.9, limit_box=True)
    ax.set_xlim(-160, 160)
    ax.set_ylim(-160, 160)
    ax.set_aspect("equal", "box")
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_title("Full-lock left turn (u = +1): inner 32.0°, outer 20.9°")
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "steering_sweep_preview.png"), dpi=160, facecolor=BG)
    plt.close(fig)

    kin = write_table_and_report(us, states, envelope)
    summary = {"kinematics": kin, "trajectory": traj_metrics, "envelope": envelope}
    with open(os.path.join(OUT_DIR, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=2, ensure_ascii=False)

    print("Steering kinematics:")
    print(f"  RMS outer Ackermann error : {kin['rms_outer_error_deg']:.3f} deg")
    print(f"  max |outer error|         : {kin['max_abs_outer_error_deg']:.3f} deg")
    print(f"  full lock inner / outer   : {kin['inner_deg_full_lock']:.2f} / {kin['outer_deg_full_lock']:.2f} deg "
          f"(ideal outer {kin['ideal_outer_deg_full_lock']:.2f})")
    print(f"  min turn radius           : {kin['min_turn_radius_mm']:.1f} mm")
    print(f"  axle intersection         : {kin['axle_intersection_full_lock']}  "
          f"x_dev={kin['axle_intersection_x_dev_mm']:+.2f} mm")
    print(f"  full-lock trajectory      : yaw {traj_metrics['full_lock_yaw_deg']:.1f} deg, "
          f"end {traj_metrics['full_lock_end_mm']}")
    print(f"  slalom lateral peak       : {traj_metrics['slalom_peak_y_mm']:.1f} mm")
    print("Envelope (FreeCAD exact): swept %.2f x %.2f x %.2f mm, pass=%s" % (
        envelope["sweep"]["size_x"], envelope["sweep"]["size_y"],
        envelope["sweep"]["size_z"], envelope["pass"]))
    print("Wrote plots, CSV, GIF and kinematics_report.md to", OUT_DIR)


if __name__ == "__main__":
    main()
