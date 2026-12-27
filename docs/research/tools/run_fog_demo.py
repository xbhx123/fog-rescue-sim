#!/usr/bin/env python3
"""Run 22nd Fog Rescue closed-loop experiments, export trajectories, 4 SVG figures,
and the offline HTML5 interactive dual-view viewer.
"""

from __future__ import annotations

import csv
import html
import json
import math
from pathlib import Path
from typing import Any

from sim_core import (
    AckermannVehicle,
    DisplayDelayBuffer,
    EventLogger22,
    FogField,
    RangeSensorArray,
    VehicleParams,
    wrap_angle,
)

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT_DIR / "data"
SCENES_DIR = DATA_DIR / "scenes"
SAMPLES_DIR = DATA_DIR / "samples"
TOOLS_DIR = ROOT_DIR / "tools"

FONT_STACK = "'Source Han Sans CN', 'Noto Sans CJK SC', 'Microsoft YaHei', sans-serif"
MONO_STACK = "'Maple Mono CN', 'DejaVu Sans Mono', monospace"


def load_centerline(csv_path: Path) -> list[dict[str, float]]:
    pts: list[dict[str, float]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            pts.append(
                {
                    "s": float(row["s_m"]),
                    "x": float(row["x_m"]),
                    "y": float(row["y_m"]),
                    "heading": float(row["heading_rad"]),
                    "ix": float(row["inner_x_m"]),
                    "iy": float(row["inner_y_m"]),
                    "ox": float(row["outer_x_m"]),
                    "oy": float(row["outer_y_m"]),
                }
            )
    return pts


def nearest_track_point(
    x: float, y: float, pts: list[dict[str, float]]
) -> tuple[int, float, float]:
    """Return (nearest_idx, signed_cross_track_error_m, s_m)."""
    best_i = 0
    best_d2 = float("inf")
    # Exclude duplicate closure point when searching
    for i in range(len(pts) - 1):
        dx = x - pts[i]["x"]
        dy = y - pts[i]["y"]
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    p = pts[best_i]
    dx = x - p["x"]
    dy = y - p["y"]
    # Left normal of heading is positive lateral error
    nx = -math.sin(p["heading"])
    ny = math.cos(p["heading"])
    cte = dx * nx + dy * ny
    return best_i, cte, p["s"]


def pure_pursuit_steer(
    vehicle: AckermannVehicle,
    pts: list[dict[str, float]],
    nearest_idx: int,
    lookahead_m: float,
    lateral_offset_m: float = 0.0,
) -> float:
    """Compute Ackermann steering angle toward lookahead point + lateral offset."""
    n = len(pts) - 1
    s0 = pts[nearest_idx]["s"]
    total_s = pts[-1]["s"]
    target_pt = pts[nearest_idx]
    for step in range(1, n):
        idx = (nearest_idx + step) % n
        ds = (pts[idx]["s"] - s0) % total_s
        if ds >= lookahead_m:
            target_pt = pts[idx]
            break

    nx = -math.sin(target_pt["heading"])
    ny = math.cos(target_pt["heading"])
    tx = target_pt["x"] + lateral_offset_m * nx
    ty = target_pt["y"] + lateral_offset_m * ny

    dx = tx - vehicle.x
    dy = ty - vehicle.y
    c, s = math.cos(vehicle.yaw), math.sin(vehicle.yaw)
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    ld = max(0.08, math.hypot(lx, ly))
    curvature = 2.0 * ly / (ld * ld)
    return math.atan(vehicle.params.wheelbase_m * curvature)


def point_in_terrain(x: float, y: float, terrain_item: dict[str, Any]) -> bool:
    if terrain_item["kind"] == "low_mound":
        return math.hypot(x - terrain_item["x_m"], y - terrain_item["y_m"]) <= terrain_item["radius_m"]
    if terrain_item["kind"] == "mesh_patch":
        x0, y0, x1, y1 = terrain_item["rect_m"]
        return x0 <= x <= x1 and y0 <= y <= y1
    return False


def simulate_run(
    scene: dict[str, Any],
    pts: list[dict[str, float]],
    mode: str,
    dt: float = 0.02,
    max_time_s: float = 15.0,
) -> dict[str, Any]:
    """Run either 'baseline_vision_only' or 'fused_vision_tof_imu'."""
    assert mode in ("baseline_vision_only", "fused_vision_tof_imu")
    params = VehicleParams()
    # Start on bottom straight before fog zone (x=0.95 -> x=2.25)
    vehicle = AckermannVehicle(x=0.72, y=0.62, yaw=0.0, v=0.55, steer=0.0, params=params)
    tof_cfg = scene["sensor_config"]["tof_array"]
    tof = RangeSensorArray(
        mount_offset_x_m=tof_cfg["mount_offset_x_m"],
        mount_offset_y_m=tof_cfg["mount_offset_y_m"],
        fov_deg=tof_cfg["fov_deg"],
        num_beams=tof_cfg["num_beams"],
        min_range_m=tof_cfg["min_range_m"],
        max_range_m=tof_cfg["max_range_m"],
        noise_std_m=tof_cfg["noise_std_m"],
        seed=2027,
    )
    fog_field = FogField(scene["fog_zones"])
    delay_s = scene["display_config"]["display_delay_ms"] / 1000.0
    display_buf = DisplayDelayBuffer(delay_s=delay_s)
    logger = EventLogger22()

    arena_w = scene["arena"]["inner_width_m"]
    arena_h = scene["arena"]["inner_height_m"]
    obstacles = scene["physical_obstacles"]
    terrains = scene["traversable_terrain"]
    dwell_rect = scene["task_placeholders"]["dwell_zone"]["rect_m"]

    frames: list[dict[str, Any]] = []
    avoid_offset_m = 0.0
    avoid_hold_steps = 0
    was_whiteout = False
    was_in_fog = False
    post_collision_steps = 0
    lap_progress_m = 0.0
    prev_s = 0.0
    started_lap = False

    n_steps = int(round(max_time_s / dt))
    for step in range(n_steps):
        t_ref = step * dt
        nearest_i, cte, s_m = nearest_track_point(vehicle.x, vehicle.y, pts)
        if not started_lap:
            prev_s = s_m
            started_lap = True
        else:
            ds = (s_m - prev_s) % pts[-1]["s"]
            if ds < 1.0:
                lap_progress_m += ds
            prev_s = s_m

        fog_alpha, visual_conf, fog_id = fog_field.evaluate(vehicle.x, vehicle.y)
        sensor_origin, readings = tof.scan(vehicle, obstacles)

        front_hits = [r for r in readings if r.hit and abs(r.angle_local_rad) <= math.radians(24.0)]
        min_front_tof = min((r.distance_m for r in front_hits), default=tof.max_range_m)

        # True physical clearances (referee layer)
        clearances = [
            (obs["id"], vehicle.clearance_to_circle(obs["x_m"], obs["y_m"], obs["radius_m"]))
            for obs in obstacles
            if obs.get("collidable", True)
        ]
        min_cyl_id, min_cyl_clr = min(clearances, key=lambda kv: kv[1])
        in_bounds = vehicle.within_bounds(arena_w, arena_h)

        # Push raw display frame into delayed display buffer
        # Note: onboard visual confidence drops inside fog; referee view preserves true scene
        disp = display_buf.push_and_sample(
            t_ref,
            {
                "x": round(vehicle.x, 4),
                "y": round(vehicle.y, 4),
                "yaw": round(vehicle.yaw, 4),
                "fog_alpha": round(fog_alpha, 4),
                "visual_confidence": round(visual_conf, 4),
            },
        )
        t_disp = disp["display_time_s"]

        # Log factual events with dual clocks
        in_fog = fog_alpha > 0.05
        is_whiteout = fog_alpha >= 0.95
        logger.update_edge_state(
            "fog_zone",
            in_fog,
            "enter_fog",
            "exit_fog",
            t_ref,
            t_disp,
            {"zone_id": fog_id},
        )
        logger.update_edge_state(
            "whiteout",
            is_whiteout,
            "whiteout_start",
            "whiteout_end",
            t_ref,
            t_disp,
            {"fog_alpha": round(fog_alpha, 3)},
        )
        if was_in_fog and not in_fog and visual_conf >= 0.85:
            logger.record("visual_recovered", t_ref, t_disp, {"s_m": round(s_m, 3)})
        was_in_fog = in_fog
        if is_whiteout:
            was_whiteout = True

        # ToF detection event (edge triggered when cylinder comes within 0.85 m)
        tof_detect = any(r.hit and r.distance_m <= 0.85 for r in front_hits)
        hit_ids = sorted({r.hit_id for r in front_hits if r.hit and r.distance_m <= 0.85 and r.hit_id})
        logger.update_edge_state(
            "tof_detect",
            tof_detect,
            "cylinder_detected",
            None,
            t_ref,
            t_disp,
            {"targets": hit_ids, "min_range_m": round(min_front_tof, 3)},
        )

        # Physical collision & boundary touch
        logger.update_edge_state(
            f"col_{min_cyl_id}",
            min_cyl_clr <= 0.0,
            "cylinder_collision",
            None,
            t_ref,
            t_disp,
            {"obstacle_id": min_cyl_id, "clearance_m": round(min_cyl_clr, 4)},
        )
        logger.update_edge_state(
            "boundary",
            not in_bounds,
            "boundary_touch",
            None,
            t_ref,
            t_disp,
            {"x": round(vehicle.x, 3), "y": round(vehicle.y, 3)},
        )

        # Traversable terrain events (never collisions)
        for tr in terrains:
            on_tr = point_in_terrain(vehicle.x, vehicle.y, tr)
            logger.update_edge_state(
                f"terrain_{tr['id']}",
                on_tr,
                "terrain_enter",
                "terrain_exit",
                t_ref,
                t_disp,
                {"terrain_id": tr["id"], "kind": tr["kind"]},
            )

        # Dwell zone trigger placeholder
        in_dwell = (
            dwell_rect[0] <= vehicle.x <= dwell_rect[2]
            and dwell_rect[1] <= vehicle.y <= dwell_rect[3]
        )
        logger.update_edge_state(
            "dwell_zone",
            in_dwell,
            "dwell_start",
            None,
            t_ref,
            t_disp,
            {"note": "placeholder_zone_pass"},
        )

        # Determine control action
        if mode == "baseline_vision_only":
            if min_cyl_clr <= 0.0:
                post_collision_steps += 1
            if post_collision_steps > 0:
                # Car stops after hitting physical cylinder
                target_v = 0.0
                target_steer = 0.0
                ctrl_state = "COLLIDED_STOP"
            elif visual_conf >= 0.35:
                target_v = 0.62
                target_steer = pure_pursuit_steer(vehicle, pts, nearest_i, lookahead_m=0.34)
                ctrl_state = "VISION_TRACK"
            else:
                # Whiteout blinds pure-vision controller; holds last heading and ignores ToF
                target_v = 0.62
                target_steer = 0.0
                ctrl_state = "WHITEOUT_BLIND"
        else:
            # Fused Vision + IMU Dead-Reckoning + ToF Corridor Avoidance
            corridor_hits = [
                r
                for r in front_hits
                if r.distance_m < 0.66 and abs(r.distance_m * math.sin(r.angle_local_rad)) < 0.21
            ]
            min_corridor_tof = min((r.distance_m for r in corridor_hits), default=tof.max_range_m)
            if corridor_hits:
                # Choose the side with larger integrated free-space moment
                free_bias = sum(r.distance_m * math.sin(r.angle_local_rad) for r in readings)
                if abs(free_bias) < 0.15:
                    # Near tie: steer toward arena interior (y=1.20)
                    avoid_offset_m = 0.26
                else:
                    avoid_offset_m = 0.26 if free_bias > 0.0 else -0.26
                avoid_hold_steps = 26
            elif avoid_hold_steps > 0:
                avoid_hold_steps -= 1
            else:
                # Smoothly decay back to centerline once past obstacle
                avoid_offset_m *= 0.88
                if abs(avoid_offset_m) < 0.01:
                    avoid_offset_m = 0.0

            if abs(avoid_offset_m) > 0.06:
                target_v = 0.30 if min_corridor_tof < 0.55 else 0.38
                ctrl_state = "TOF_AVOID_IN_FOG" if fog_alpha > 0.25 else "TOF_AVOID"
            elif fog_alpha > 0.25:
                target_v = 0.40
                ctrl_state = "IMU_DR_IN_FOG"
            else:
                # Curvature-regulated speed (similar to Nav2 RPP) to prevent curve overshoot
                in_curve = abs(pts[nearest_i]["heading"] % math.pi) > 0.08 or (
                    pts[nearest_i]["x"] < 0.95 or pts[nearest_i]["x"] > 2.25
                )
                target_v = 0.46 if in_curve else 0.64
                ctrl_state = "VISION_TRACK"

            # Pure pursuit uses visual lane when clear, or dead-reckoning pose map when fogged
            lookahead = 0.26 if (abs(avoid_offset_m) > 0.06 or ctrl_state == "VISION_TRACK" and target_v < 0.55) else 0.34
            target_steer = pure_pursuit_steer(
                vehicle, pts, nearest_i, lookahead_m=lookahead, lateral_offset_m=avoid_offset_m
            )

        frames.append(
            {
                "step": step,
                "referee_time_s": round(t_ref, 4),
                "display_time_s": t_disp,
                "x": round(vehicle.x, 4),
                "y": round(vehicle.y, 4),
                "yaw": round(vehicle.yaw, 4),
                "v": round(vehicle.v, 4),
                "steer_deg": round(math.degrees(vehicle.steer), 2),
                "obb": [[round(px, 4), round(py, 4)] for px, py in vehicle.obb_corners()],
                "s_m": round(s_m, 4),
                "cross_track_error_m": round(cte, 4),
                "fog_alpha": round(fog_alpha, 4),
                "visual_confidence": round(visual_conf, 4),
                "display_fog_alpha": disp["fog_alpha"],
                "display_visual_confidence": disp["visual_confidence"],
                "display_x": disp["x"],
                "display_y": disp["y"],
                "display_yaw": disp["yaw"],
                "min_front_tof_m": round(min_front_tof, 4),
                "min_cylinder_clearance_m": round(min_cyl_clr, 4),
                "in_bounds": in_bounds,
                "ctrl_state": ctrl_state,
                "sensor_origin": [round(sensor_origin[0], 4), round(sensor_origin[1], 4)],
                "tof_rays": [
                    {
                        "ang": round(r.angle_local_rad, 4),
                        "d": round(r.distance_m, 4),
                        "hit": r.hit,
                        "hx": round(r.hit_point[0], 4),
                        "hy": round(r.hit_point[1], 4),
                    }
                    for r in readings
                ],
            }
        )

        # Stop early for baseline shortly after collision, or for fused after 1 full lap
        if mode == "baseline_vision_only" and post_collision_steps >= 28:
            break
        if mode == "fused_vision_tof_imu" and was_whiteout and lap_progress_m >= pts[-1]["s"] - 0.15:
            break

        vehicle.step(target_v, target_steer, dt)

    metrics = logger.training_metrics(frames)
    metrics["lap_progress_m"] = round(lap_progress_m, 3)
    return {
        "schema_version": "1.0.0",
        "scene_id": scene["scene_id"],
        "mode": mode,
        "dt_s": dt,
        "display_delay_ms": scene["display_config"]["display_delay_ms"],
        "vehicle_params": {
            "length_m": params.length_m,
            "width_m": params.width_m,
            "wheelbase_m": params.wheelbase_m,
        },
        "metrics": metrics,
        "events": [e.to_dict() for e in logger.events],
        "frames": frames,
    }


# ---------------------------------------------------------------------------
# Vector SVG generation (zero pixelation in HTML / PDF)
# ---------------------------------------------------------------------------

def svg_header(width: int, height: int, bg: str = "#ffffff") -> str:
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
        f'width="{width}" height="{height}" style="font-family: {FONT_STACK}; background: {bg};">\n'
    )


def build_fig_21_oval(scene21: dict[str, Any], pts21: list[dict[str, float]]) -> str:
    W, H = 900, 620
    # Outer field 8x7 m, white cloth 5.5x4.5 m, core 5x4 m centered at (2.5, 2.0)
    # Map world [-0.6, 5.6] x [-0.6, 4.6] into SVG canvas
    pad_l, pad_r, pad_t, pad_b = 70, 50, 70, 70
    world_x0, world_x1 = -0.5, 5.5
    world_y0, world_y1 = -0.5, 4.5
    scale = min((W - pad_l - pad_r) / (world_x1 - world_x0), (H - pad_t - pad_b) / (world_y1 - world_y0))
    ox = pad_l + ((W - pad_l - pad_r) - scale * (world_x1 - world_x0)) / 2.0
    oy = pad_t + ((H - pad_t - pad_b) - scale * (world_y1 - world_y0)) / 2.0

    def tx(wx: float) -> float:
        return ox + (wx - world_x0) * scale

    def ty(wy: float) -> float:
        return oy + (world_y1 - wy) * scale

    parts = [svg_header(W, H, "#f8fafc")]
    parts.append(
        f'<text x="450" y="34" text-anchor="middle" font-size="18" font-weight="700" fill="#0f172a">'
        f'第 21 届人工智能模型组 5×4 m 示例环道几何重构图（F01 / M03 / M06）</text>\n'
    )
    parts.append(
        f'<text x="450" y="54" text-anchor="middle" font-size="12" fill="#475569">'
        f'左下原点 (0,0) · 闭合中心线长 11.368 m · 6 个隐藏穿越面 + 拱门（2 月版历史基线，不直接按比例缩放至 22 届）</text>\n'
    )

    # White cloth 5.5 x 4.5 m
    parts.append(
        f'<rect x="{tx(-0.25):.1f}" y="{ty(4.25):.1f}" width="{5.5*scale:.1f}" height="{4.5*scale:.1f}" '
        f'fill="#ffffff" stroke="#94a3b8" stroke-width="1.5" stroke-dasharray="6,4"/>\n'
    )
    parts.append(
        f'<text x="{tx(-0.20):.1f}" y="{ty(4.28):.1f}" font-size="11" fill="#64748b">白色喷绘布 5.50 × 4.50 m</text>\n'
    )

    # Core arena 5.0 x 4.0 m
    parts.append(
        f'<rect x="{tx(0):.1f}" y="{ty(4.0):.1f}" width="{5.0*scale:.1f}" height="{4.0*scale:.1f}" '
        f'fill="#eff6ff" stroke="#1d4ed8" stroke-width="2"/>\n'
    )
    parts.append(
        f'<text x="{tx(0.08):.1f}" y="{ty(3.82):.1f}" font-size="12" font-weight="600" fill="#1d4ed8">核心行驶区 5.00 × 4.00 m</text>\n'
    )

    # Road band (outer - inner polygon)
    outer_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(p['ox']):.1f},{ty(p['oy']):.1f}" for i, p in enumerate(pts21)) + " Z"
    inner_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(p['ix']):.1f},{ty(p['iy']):.1f}" for i, p in enumerate(pts21)) + " Z"
    center_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(p['x']):.1f},{ty(p['y']):.1f}" for i, p in enumerate(pts21)) + " Z"
    parts.append(f'<path d="{outer_d} {inner_d}" fill="#cbd5e1" fill-rule="evenodd" stroke="#334155" stroke-width="1.5"/>\n')
    parts.append(f'<path d="{center_d}" fill="none" stroke="#0f172a" stroke-width="1.5" stroke-dasharray="5,4"/>\n')

    # Semicircle centers & radius annotations
    for cx, cy, lbl in [(1.70, 2.00, "C1 (1.70, 2.00)"), (3.30, 2.00, "C2 (3.30, 2.00)")]:
        parts.append(f'<circle cx="{tx(cx):.1f}" cy="{ty(cy):.1f}" r="4" fill="#dc2626"/>\n')
        parts.append(f'<text x="{tx(cx):.1f}" y="{ty(cy) + 18:.1f}" text-anchor="middle" font-size="11" fill="#991b1b">{lbl}</text>\n')

    # Radius ray on left semicircle
    parts.append(
        f'<line x1="{tx(1.70):.1f}" y1="{ty(2.00):.1f}" x2="{tx(1.70 - 1.30*0.707):.1f}" y2="{ty(2.00 + 1.30*0.707):.1f}" '
        f'stroke="#dc2626" stroke-width="1.3" stroke-dasharray="3,3"/>\n'
    )
    parts.append(
        f'<text x="{tx(1.12):.1f}" y="{ty(2.58):.1f}" font-size="11" font-weight="600" fill="#dc2626">R_c = 1.30 m (路宽 0.40 m)</text>\n'
    )

    # Margin annotations
    parts.append(f'<text x="{tx(0.10):.1f}" y="{ty(2.00):.1f}" text-anchor="middle" font-size="10" fill="#334155">0.20 m</text>\n')
    parts.append(f'<text x="{tx(2.50):.1f}" y="{ty(0.24):.1f}" text-anchor="middle" font-size="11" fill="#334155">下/上边距 0.50 m · 直道 1.60 m</text>\n')

    # Hidden gates and arch
    for g in scene21["historical_feb_checkers"]["hidden_gates"]:
        gx, gy = g["x_m"], g["y_m"]
        nx, ny = g["normal"]
        # Draw perpendicular to normal (across road)
        px_dir, py_dir = -ny, nx
        hw = g["half_width_m"]
        parts.append(
            f'<line x1="{tx(gx - hw*px_dir):.1f}" y1="{ty(gy - hw*py_dir):.1f}" '
            f'x2="{tx(gx + hw*px_dir):.1f}" y2="{ty(gy + hw*py_dir):.1f}" '
            f'stroke="#059669" stroke-width="3"/>\n'
        )
        parts.append(
            f'<text x="{tx(gx):.1f}" y="{ty(gy) - 10:.1f}" text-anchor="middle" font-size="10" font-weight="600" fill="#065f46">{g["id"]}</text>\n'
        )

    arch = scene21["historical_feb_checkers"]["arch_finish"]
    parts.append(
        f'<rect x="{tx(arch["x_m"]) - 4:.1f}" y="{ty(arch["y_m"]) - 24:.1f}" width="8" height="48" fill="#f59e0b" stroke="#92400e" stroke-width="1.2"/>\n'
    )
    parts.append(
        f'<text x="{tx(arch["x_m"]):.1f}" y="{ty(arch["y_m"]) - 28:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#b45309">拱门 arch_finish</text>\n'
    )

    # Sample coins
    for c in scene21["historical_feb_checkers"]["sample_coins"]:
        parts.append(f'<circle cx="{tx(c["x_m"]):.1f}" cy="{ty(c["y_m"]):.1f}" r="6" fill="#facc15" stroke="#ca8a04" stroke-width="1.5"/>\n')

    # Bottom footer
    parts.append(
        f'<text x="70" y="594" font-size="11" fill="#475569">图例：虚线=中心线 | 绿线=隐藏穿越面 (≥5/6) | 橙框=起终点拱门 | 黄圆=历史金币点位</text>\n'
    )
    parts.append("</svg>\n")
    return "".join(parts)


def build_fig_22_fog_demo(
    scene22: dict[str, Any],
    pts22: list[dict[str, float]],
    res_base: dict[str, Any],
    res_fused: dict[str, Any],
) -> str:
    W, H = 920, 660
    pad_l, pad_r, pad_t, pad_b = 65, 45, 76, 85
    wx0, wx1 = -0.15, 3.35
    wy0, wy1 = -0.15, 2.55
    scale = min((W - pad_l - pad_r) / (wx1 - wx0), (H - pad_t - pad_b) / (wy1 - wy0))
    ox = pad_l + ((W - pad_l - pad_r) - scale * (wx1 - wx0)) / 2.0
    oy = pad_t + ((H - pad_t - pad_b) - scale * (wy1 - wy0)) / 2.0

    def tx(wx: float) -> float:
        return ox + (wx - wx0) * scale

    def ty(wy: float) -> float:
        return oy + (wy1 - wy) * scale

    parts = [svg_header(W, H, "#ffffff")]
    parts.append(
        f'<text x="460" y="32" text-anchor="middle" font-size="18" font-weight="700" fill="#0f172a">'
        f'第 22 届「雾境驰援」3.20 × 2.40 m 实验场与核心避障对比（裁判全局俯视）</text>\n'
    )
    parts.append(
        f'<text x="460" y="54" text-anchor="middle" font-size="12" fill="#475569">'
        f'蓝色底面 + 0.05 m 黄带（外包 3.30 × 2.50 m）· 纯视觉基线在近全白雾区撞柱 · 视觉+航位+ToF 融合实现 0 碰撞 0 出界绕障</text>\n'
    )

    # Yellow border outer 3.30 x 2.50 m
    parts.append(
        f'<rect x="{tx(-0.05):.1f}" y="{ty(2.45):.1f}" width="{3.30*scale:.1f}" height="{2.50*scale:.1f}" '
        f'fill="#facc15" stroke="#a16207" stroke-width="1.5"/>\n'
    )
    # Blue arena inner 3.20 x 2.40 m
    parts.append(
        f'<rect x="{tx(0):.1f}" y="{ty(2.40):.1f}" width="{3.20*scale:.1f}" height="{2.40*scale:.1f}" '
        f'fill="#1e40af" stroke="#0f172a" stroke-width="1.5"/>\n'
    )

    # Virtual road (white band + dark edges)
    outer_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(p['ox']):.1f},{ty(p['oy']):.1f}" for i, p in enumerate(pts22)) + " Z"
    inner_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(p['ix']):.1f},{ty(p['iy']):.1f}" for i, p in enumerate(pts22)) + " Z"
    center_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(p['x']):.1f},{ty(p['y']):.1f}" for i, p in enumerate(pts22)) + " Z"
    parts.append(f'<path d="{outer_d} {inner_d}" fill="#f8fafc" fill-rule="evenodd" stroke="#0f172a" stroke-width="2.5"/>\n')
    parts.append(f'<path d="{center_d}" fill="none" stroke="#94a3b8" stroke-width="1.2" stroke-dasharray="5,4"/>\n')

    # Fog zone (outer progressive + core whiteout)
    fz = scene22["fog_zones"][0]
    fx0, fy0, fx1, fy1 = fz["outer_rect_m"]
    cx0, cy0, cx1, cy1 = fz["core_rect_m"]
    parts.append(
        f'<rect x="{tx(fx0):.1f}" y="{ty(fy1):.1f}" width="{(fx1-fx0)*scale:.1f}" height="{(fy1-fy0)*scale:.1f}" '
        f'fill="#e2e8f0" fill-opacity="0.58" stroke="#cbd5e1" stroke-width="1.8" stroke-dasharray="6,4" rx="8"/>\n'
    )
    parts.append(
        f'<rect x="{tx(cx0):.1f}" y="{ty(cy1):.1f}" width="{(cx1-cx0)*scale:.1f}" height="{(cy1-cy0)*scale:.1f}" '
        f'fill="#ffffff" fill-opacity="0.72" stroke="#64748b" stroke-width="1.4" stroke-dasharray="3,3" rx="6"/>\n'
    )
    parts.append(
        f'<text x="{tx(1.65):.1f}" y="{ty(1.06):.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#f8fafc">'
        f'雾区（核心区车端近全白 fog_alpha=0.98）</text>\n'
    )

    # Traversable terrain: low mounds and mesh patch
    for tr in scene22["traversable_terrain"]:
        if tr["kind"] == "low_mound":
            parts.append(
                f'<circle cx="{tx(tr["x_m"]):.1f}" cy="{ty(tr["y_m"]):.1f}" r="{tr["radius_m"]*scale:.1f}" '
                f'fill="#38bdf8" fill-opacity="0.38" stroke="#0284c7" stroke-width="1.5" stroke-dasharray="3,2"/>\n'
            )
            parts.append(
                f'<text x="{tx(tr["x_m"]):.1f}" y="{ty(tr["y_m"]) - tr["radius_m"]*scale - 5:.1f}" '
                f'text-anchor="middle" font-size="10" fill="#bae6fd">矮丘(可驶过)</text>\n'
            )
        elif tr["kind"] == "mesh_patch":
            mx0, my0, mx1, my1 = tr["rect_m"]
            parts.append(
                f'<rect x="{tx(mx0):.1f}" y="{ty(my1):.1f}" width="{(mx1-mx0)*scale:.1f}" height="{(my1-my0)*scale:.1f}" '
                f'fill="#22d3ee" fill-opacity="0.28" stroke="#06b6d4" stroke-width="1.5"/>\n'
            )
            parts.append(
                f'<text x="{tx(0.5*(mx0+mx1)):.1f}" y="{ty(my1) - 6:.1f}" text-anchor="middle" font-size="10" fill="#a5f3fc">网格(可驶过)</text>\n'
            )

    # Physical cylinders
    for obs in scene22["physical_obstacles"]:
        parts.append(
            f'<circle cx="{tx(obs["x_m"]):.1f}" cy="{ty(obs["y_m"]):.1f}" r="{obs["radius_m"]*scale:.1f}" '
            f'fill="#dc2626" stroke="#7f1d1d" stroke-width="2"/>\n'
        )
        lbl_col = "#991b1b" if obs.get("in_fog_zone") else "#fef08a"
        lbl_y = ty(obs["y_m"]) + obs["radius_m"]*scale + 13 if obs.get("in_fog_zone") else ty(obs["y_m"]) - obs["radius_m"]*scale - 6
        parts.append(
            f'<text x="{tx(obs["x_m"]):.1f}" y="{lbl_y:.1f}" '
            f'text-anchor="middle" font-size="11" font-weight="700" fill="{lbl_col}">{obs["id"]} (r=0.06m)</text>\n'
        )

    # Trajectories
    fused_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(f['x']):.1f},{ty(f['y']):.1f}" for i, f in enumerate(res_fused["frames"]))
    base_d = " ".join(f"{'M' if i == 0 else 'L'}{tx(f['x']):.1f},{ty(f['y']):.1f}" for i, f in enumerate(res_base["frames"]))
    parts.append(f'<path d="{fused_d}" fill="none" stroke="#10b981" stroke-width="3.2" stroke-linecap="round"/>\n')
    parts.append(f'<path d="{base_d}" fill="none" stroke="#f97316" stroke-width="2.6" stroke-dasharray="6,3"/>\n')

    # Pick key ToF avoidance frame in fog for OBB & ToF ray fan illustration
    avoid_frame = next((f for f in res_fused["frames"] if f["ctrl_state"] == "TOF_AVOID_IN_FOG" and f["x"] > 1.38), res_fused["frames"][len(res_fused["frames"]) // 4])
    sox, soy = avoid_frame["sensor_origin"]
    for ray in avoid_frame["tof_rays"]:
        color = "#ef4444" if ray["hit"] else "#34d399"
        opacity = "0.85" if ray["hit"] else "0.35"
        parts.append(
            f'<line x1="{tx(sox):.1f}" y1="{ty(soy):.1f}" x2="{tx(ray["hx"]):.1f}" y2="{ty(ray["hy"]):.1f}" '
            f'stroke="{color}" stroke-width="1.2" stroke-opacity="{opacity}"/>\n'
        )
    obb_pts = " ".join(f"{tx(p[0]):.1f},{ty(p[1]):.1f}" for p in avoid_frame["obb"])
    parts.append(f'<polygon points="{obb_pts}" fill="#10b981" fill-opacity="0.75" stroke="#064e3b" stroke-width="1.8"/>\n')

    # Baseline collision marker
    bf_last = res_base["frames"][-1]
    parts.append(f'<circle cx="{tx(bf_last["x"]):.1f}" cy="{ty(bf_last["y"]):.1f}" r="7" fill="none" stroke="#f97316" stroke-width="2.5"/>\n')
    parts.append(
        f'<text x="{tx(bf_last["x"]) - 10:.1f}" y="{ty(bf_last["y"]) + 24:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#fed7aa">'
        f'基线撞柱停机 (t={bf_last["referee_time_s"]:.2f}s)</text>\n'
    )

    # Start marker
    sf = res_fused["frames"][0]
    parts.append(f'<circle cx="{tx(sf["x"]):.1f}" cy="{ty(sf["y"]):.1f}" r="5" fill="#16a34a" stroke="#064e3b" stroke-width="1.5"/>\n')
    parts.append(f'<text x="{tx(sf["x"]):.1f}" y="{ty(sf["y"]) + 18:.1f}" text-anchor="middle" font-size="10.5" font-weight="700" fill="#064e3b">起点</text>\n')

    # Legend bar at bottom
    parts.append(
        f'<rect x="65" y="592" width="810" height="52" rx="6" fill="#f1f5f9" stroke="#cbd5e1" stroke-width="1"/>\n'
        f'<line x1="85" y1="612" x2="115" y2="612" stroke="#10b981" stroke-width="3.2"/>'
        f'<text x="122" y="616" font-size="11" fill="#0f172a">融合轨迹（视觉+航位+ToF 绕障，0 碰撞）</text>'
        f'<line x1="395" y1="612" x2="425" y2="612" stroke="#f97316" stroke-width="2.6" stroke-dasharray="6,3"/>'
        f'<text x="432" y="616" font-size="11" fill="#0f172a">纯视觉基线（白雾盲走撞柱）</text>'
        f'<circle cx="660" cy="612" r="6" fill="#dc2626"/>'
        f'<text x="672" y="616" font-size="11" fill="#0f172a">实体圆柱（仅车载测距可见）</text>'
        f'<text x="85" y="635" font-size="10" fill="#475569">工程假设道路：中心半径 0.58 m，路宽 0.50 m，车体 0.28×0.22 m（满足 ≤0.30 m 覆盖矩形），内沿 3.20×2.40 m</text>\n'
    )
    parts.append("</svg>\n")
    return "".join(parts)


def build_fig_22_dual_views(
    scene22: dict[str, Any],
    pts22: list[dict[str, float]],
    res_fused: dict[str, Any],
) -> str:
    """Render 3 key moments comparing Referee Global View vs Onboard Dual 720x540 Viewports."""
    W, H = 960, 620
    frames = res_fused["frames"]
    # Pick 3 key moments: pre-fog, whiteout core avoidance, post-fog recovery
    f_pre = next((f for f in frames if f["x"] >= 1.05), frames[10])
    f_fog = next(
        (f for f in frames if f["fog_alpha"] >= 0.97 and f["display_fog_alpha"] >= 0.96 and 1.42 <= f["x"] <= 1.78),
        frames[len(frames) // 5],
    )
    f_rec = next((f for f in frames if f["x"] >= 2.22 and f["fog_alpha"] < 0.05), frames[len(frames) // 2])

    moments = [
        ("阶段 1：入雾前正常视觉", f_pre),
        ("阶段 2：浓雾白化 + ToF 绕柱", f_fog),
        ("阶段 3：出雾恢复视觉循迹", f_rec),
    ]

    parts = [svg_header(W, H, "#f8fafc")]
    parts.append(
        f'<text x="480" y="30" text-anchor="middle" font-size="17" font-weight="700" fill="#0f172a">'
        f'双视角与双时钟对比：裁判全局视口 vs 车端手机 720×540 双逻辑视口（融合方案）</text>\n'
    )
    parts.append(
        f'<text x="480" y="50" text-anchor="middle" font-size="11.5" fill="#475569">'
        f'注意阶段 2：车载第一视角画面已近全白（fog_alpha={f_fog["display_fog_alpha"]:.2f}），裁判层仍完整可见障碍；显示时钟滞后于裁判时钟 {res_fused["display_delay_ms"]} ms</text>\n'
    )

    col_w = 295
    gap = 18
    x_starts = [20, 20 + col_w + gap, 20 + 2 * (col_w + gap)]

    for col_idx, (title, fr) in enumerate(moments):
        bx = x_starts[col_idx]
        # Card background
        parts.append(f'<rect x="{bx}" y="66" width="{col_w}" height="534" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>\n')
        parts.append(f'<text x="{bx + col_w/2:.1f}" y="88" text-anchor="middle" font-size="13" font-weight="700" fill="#0f172a">{title}</text>\n')
        parts.append(
            f'<text x="{bx + col_w/2:.1f}" y="106" text-anchor="middle" font-size="10.5" font-family="{MONO_STACK}" fill="#334155">'
            f't_ref={fr["referee_time_s"]:.2f}s | t_disp={fr["display_time_s"]:.2f}s</text>\n'
        )

        # Panel A: Referee local top-down (265 x 134)
        px0, py0, pw, ph = bx + 15, 130, col_w - 30, 134
        parts.append(f'<text x="{px0}" y="{py0 - 5}" font-size="10.5" font-weight="600" fill="#1e3a8a">裁判视角（真值位姿 + 障碍全见）</text>\n')
        parts.append(f'<rect x="{px0}" y="{py0}" width="{pw}" height="{ph}" fill="#1e40af" stroke="#0f172a" stroke-width="1.2"/>\n')
        # Map local region around arena [0.4, 2.8] x [0.1, 1.5]
        s_ref = min(pw / 2.4, ph / 1.4)
        def rtx(wx: float) -> float:
            return px0 + (wx - 0.4) * s_ref
        def rty(wy: float) -> float:
            return py0 + (1.45 - wy) * s_ref

        # Road strip in bottom straight
        parts.append(f'<rect x="{px0}" y="{rty(0.87):.1f}" width="{pw}" height="{0.50*s_ref:.1f}" fill="#f8fafc"/>\n')
        # Fog rect
        fz = scene22["fog_zones"][0]["outer_rect_m"]
        parts.append(
            f'<rect x="{rtx(fz[0]):.1f}" y="{rty(fz[3]):.1f}" width="{(fz[2]-fz[0])*s_ref:.1f}" height="{(fz[3]-fz[1])*s_ref:.1f}" '
            f'fill="#e2e8f0" fill-opacity="0.5" stroke="#64748b" stroke-dasharray="3,2"/>\n'
        )
        # Cylinder
        c1 = scene22["physical_obstacles"][0]
        parts.append(f'<circle cx="{rtx(c1["x_m"]):.1f}" cy="{rty(c1["y_m"]):.1f}" r="{max(3.5, c1["radius_m"]*s_ref):.1f}" fill="#dc2626"/>\n')
        # ToF rays in referee view
        sox, soy = fr["sensor_origin"]
        for ray in fr["tof_rays"][::2]:
            hx = max(0.42, min(2.78, ray["hx"]))
            hy = max(0.10, min(1.42, ray["hy"]))
            col = "#ef4444" if ray["hit"] else "#34d399"
            parts.append(f'<line x1="{rtx(sox):.1f}" y1="{rty(soy):.1f}" x2="{rtx(hx):.1f}" y2="{rty(hy):.1f}" stroke="{col}" stroke-width="1"/>\n')
        obb_str = " ".join(f"{rtx(p[0]):.1f},{rty(p[1]):.1f}" for p in fr["obb"])
        parts.append(f'<polygon points="{obb_str}" fill="#10b981" stroke="#064e3b" stroke-width="1.2"/>\n')

        # Panel B: Onboard Top View 720x540 (265 x 134)
        py1 = 292
        parts.append(f'<text x="{px0}" y="{py1 - 5}" font-size="10.5" font-weight="600" fill="#0f766e">车端俯视逻辑口 (720×540 延迟帧)</text>\n')
        parts.append(f'<rect x="{px0}" y="{py1}" width="{pw}" height="{ph}" fill="#1d4ed8" stroke="#0f172a" stroke-width="1.2"/>\n')
        parts.append(f'<rect x="{px0}" y="{py1 + 0.40*ph:.1f}" width="{pw}" height="{0.36*ph:.1f}" fill="#ffffff" stroke="#0f172a" stroke-width="1"/>\n')
        # Car icon at center of top viewport
        cx_v = px0 + pw * 0.5
        cy_v = py1 + ph * 0.58 - (fr["display_y"] - 0.62) * s_ref
        parts.append(f'<rect x="{cx_v - 14:.1f}" y="{cy_v - 10:.1f}" width="28" height="20" rx="3" fill="#22c55e" stroke="#064e3b" stroke-width="1.2"/>\n')
        # Fog white overlay on top view
        if fr["display_fog_alpha"] > 0.02:
            parts.append(f'<rect x="{px0}" y="{py1}" width="{pw}" height="{ph}" fill="#ffffff" fill-opacity="{min(0.95, fr["display_fog_alpha"]):.2f}"/>\n')

        # Panel C: Onboard First-Person View 720x540 (265 x 130)
        py2 = 458
        ph2 = 122
        parts.append(f'<text x="{px0}" y="{py2 - 4}" font-size="10.5" font-weight="600" fill="#7c2d12">车端第一视角逻辑口 (720×540)</text>\n')
        parts.append(f'<rect x="{px0}" y="{py2}" width="{pw}" height="{ph2}" fill="#1e3a8a" stroke="#0f172a" stroke-width="1.2"/>\n')
        # Horizon & trapezoidal perspective road
        hy_p = py2 + 42
        parts.append(f'<rect x="{px0}" y="{py2}" width="{pw}" height="42" fill="#e2e8f0"/>\n')
        shift = -(fr["display_y"] - 0.62) * 140.0
        road_poly = f"{px0 + pw*0.42 + shift*0.3:.1f},{hy_p} {px0 + pw*0.58 + shift*0.3:.1f},{hy_p} {px0 + pw*0.86 + shift:.1f},{py2+ph2} {px0 + pw*0.14 + shift:.1f},{py2+ph2}"
        parts.append(f'<polygon points="{road_poly}" fill="#ffffff" stroke="#0f172a" stroke-width="1.8"/>\n')
        # Fog occlusion on FPV (whiteout)
        if fr["display_fog_alpha"] > 0.02:
            parts.append(f'<rect x="{px0}" y="{py2}" width="{pw}" height="{ph2}" fill="#f8fafc" fill-opacity="{fr["display_fog_alpha"]:.2f}"/>\n')
        parts.append(f'<rect x="{px0 + 2}" y="{py2 + ph2 - 20}" width="{pw - 4}" height="18" rx="3" fill="#f8fafc" fill-opacity="0.88"/>\n')
        parts.append(
            f'<text x="{px0 + 6}" y="{py2 + ph2 - 7}" font-size="9.5" font-family="{MONO_STACK}" fill="#0f172a">'
            f'vis={fr["display_visual_confidence"]:.2f} | ToF={fr["min_front_tof_m"]:.2f}m | {fr["ctrl_state"]}</text>\n'
        )

    parts.append("</svg>\n")
    return "".join(parts)


def build_fig_22_telemetry(res_base: dict[str, Any], res_fused: dict[str, Any]) -> str:
    W, H = 920, 560
    parts = [svg_header(W, H, "#ffffff")]
    parts.append(
        f'<text x="460" y="30" text-anchor="middle" font-size="17" font-weight="700" fill="#0f172a">'
        f'第 22 届雾区测试时序指标对比（速度、雾浓度、ToF 实测距柱与双时钟）</text>\n'
    )

    f_fused = res_fused["frames"]
    f_base = res_base["frames"]
    max_t = max(f_fused[-1]["referee_time_s"], f_base[-1]["referee_time_s"])

    panels = [
        ("车速 v (m/s) 与控制降速", 66, 130, 0.0, 0.80, lambda fr: fr["v"], "#0284c7", "#f97316"),
        ("雾白化度 fog_alpha（车端视角遮蔽）", 224, 130, 0.0, 1.05, lambda fr: fr["fog_alpha"], "#6366f1", "#94a3b8"),
        ("车体距实体圆柱最小物理净距 (m)", 382, 130, 0.0, 1.20, lambda fr: min(1.20, max(0.0, fr["min_cylinder_clearance_m"])), "#10b981", "#dc2626"),
    ]

    x0, pw = 76, 800
    for title, y0, ph, ymin, ymax, fn, col_fused, col_base in panels:
        parts.append(f'<text x="{x0}" y="{y0 - 6}" font-size="12" font-weight="700" fill="#1e293b">{title}</text>\n')
        parts.append(f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1"/>\n')

        # Horizontal grid lines
        for frac in (0.0, 0.5, 1.0):
            gy = y0 + ph - frac * ph
            val = ymin + frac * (ymax - ymin)
            parts.append(f'<line x1="{x0}" y1="{gy:.1f}" x2="{x0+pw}" y2="{gy:.1f}" stroke="#e2e8f0" stroke-width="1"/>\n')
            parts.append(f'<text x="{x0 - 8}" y="{gy + 4:.1f}" text-anchor="end" font-size="10" fill="#64748b">{val:.2f}</text>\n')

        def make_path(frames_list: list[dict[str, Any]]) -> str:
            pts_str = []
            for i, fr in enumerate(frames_list):
                px = x0 + (fr["referee_time_s"] / max_t) * pw
                val = max(ymin, min(ymax, fn(fr)))
                py = y0 + ph - ((val - ymin) / (ymax - ymin)) * ph
                pts_str.append(f"{'M' if i == 0 else 'L'}{px:.1f},{py:.1f}")
            return " ".join(pts_str)

        parts.append(f'<path d="{make_path(f_fused)}" fill="none" stroke="{col_fused}" stroke-width="2.4"/>\n')
        parts.append(f'<path d="{make_path(f_base)}" fill="none" stroke="{col_base}" stroke-width="2.0" stroke-dasharray="5,3"/>\n')

    # Zero-clearance line on bottom panel
    zero_y = 382 + 130
    parts.append(f'<text x="{x0 + 10}" y="{zero_y - 8}" font-size="10" font-weight="600" fill="#dc2626">净距=0 即物理碰撞（基线在 t≈{f_base[-1]["referee_time_s"]:.2f}s 撞柱）</text>\n')

    # X-axis ticks
    for sec in range(0, int(math.ceil(max_t)) + 1, 2):
        px = x0 + (sec / max_t) * pw
        if px <= x0 + pw + 1:
            parts.append(f'<text x="{px:.1f}" y="532" text-anchor="middle" font-size="10.5" fill="#475569">{sec}s</text>\n')
    parts.append(f'<text x="476" y="550" text-anchor="middle" font-size="11" fill="#334155">裁判时钟 referee_time_s（实线=融合策略，虚线=纯视觉基线）</text>\n')
    parts.append("</svg>\n")
    return "".join(parts)


def build_offline_viewer(
    scene22: dict[str, Any],
    pts22: list[dict[str, float]],
    res_base: dict[str, Any],
    res_fused: dict[str, Any],
) -> str:
    payload = {
        "scene": scene22,
        "centerline": [[p["x"], p["y"], p["ix"], p["iy"], p["ox"], p["oy"]] for p in pts22],
        "runs": {
            "fused": res_fused,
            "baseline": res_base,
        },
    }
    json_blob = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
    # Prevent accidental </script> termination
    json_blob = json_blob.replace("</", "<\\/")

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>第 22 届雾境驰援 · 仿真双视角回放查看器（静音离线版）</title>
<style>
  :root {{ --bg:#0f172a; --panel:#1e293b; --card:#0b1220; --text:#e2e8f0; --muted:#94a3b8; --accent:#10b981; --warn:#f97316; }}
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; padding: 14px; background: var(--bg); color: var(--text); font-family: {FONT_STACK}; }}
  header {{ display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 10px; margin-bottom: 12px; }}
  h1 {{ font-size: 18px; margin: 0; }}
  .badge {{ font-size: 12px; color: #cbd5e1; background: #334155; padding: 4px 10px; border-radius: 999px; }}
  .grid {{ display: grid; grid-template-columns: 1.15fr 1fr; gap: 12px; align-items: start; }}
  .card {{ background: var(--panel); border: 1px solid #334155; border-radius: 10px; padding: 12px; }}
  .card h2 {{ font-size: 14px; margin: 0 0 8px 0; color: #f8fafc; display: flex; justify-content: space-between; }}
  canvas {{ width: 100%; height: auto; display: block; border-radius: 6px; background: #020617; }}
  .phone-shell {{ background: #020617; border: 3px solid #475569; border-radius: 16px; padding: 10px; display: flex; flex-direction: column; gap: 8px; max-width: 390px; margin: 0 auto; }}
  .phone-shell.landscape {{ max-width: 100%; flex-direction: row; }}
  .phone-shell.landscape .vp-wrap {{ flex: 1; }}
  .vp-label {{ font-size: 11px; color: var(--muted); margin-bottom: 3px; }}
  .controls {{ margin-top: 12px; display: flex; flex-wrap: wrap; gap: 10px; align-items: center; }}
  button, select {{ background: #334155; color: #f8fafc; border: 1px solid #475569; border-radius: 6px; padding: 6px 12px; cursor: pointer; font-size: 13px; }}
  button:hover {{ background: #475569; }}
  input[type=range] {{ flex: 1; min-width: 200px; }}
  .stats {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 8px; margin-top: 10px; }}
  .stat {{ background: var(--card); border: 1px solid #334155; border-radius: 6px; padding: 8px; }}
  .stat .k {{ font-size: 11px; color: var(--muted); }}
  .stat .v {{ font-size: 15px; font-weight: 700; font-family: {MONO_STACK}; margin-top: 2px; }}
  .events {{ margin-top: 10px; max-height: 155px; overflow-y: auto; font-size: 12px; background: var(--card); border: 1px solid #334155; border-radius: 6px; padding: 8px; }}
  .ev-row {{ display: flex; gap: 10px; padding: 3px 4px; border-bottom: 1px solid #1e293b; font-family: {MONO_STACK}; }}
  .ev-row.active {{ background: #1e3a8a; color: #ffffff; }}
  @media (max-width: 920px) {{ .grid {{ grid-template-columns: 1fr; }} }}
</style>
</head>
<body>
<header>
  <h1>第 22 届「雾境驰援」双视角离线回放查看器</h1>
  <span class="badge">静音模式 · 正式计分未公布 (official_score = null) · 工程假设实验场 3.20×2.40 m</span>
</header>

<div class="grid">
  <div class="card">
    <h2><span>裁判全局视图（物理层 + ToF 测距 + 真实轨迹）</span><span id="stateBadge" style="color:#34d399"></span></h2>
    <canvas id="refCanvas" width="760" height="570"></canvas>
  </div>

  <div class="card">
    <h2>
      <span>车载手机屏模拟（约 5 英寸 · 双 720×540 逻辑口）</span>
      <button id="layoutBtn" type="button">切换横屏布局</button>
    </h2>
    <div id="phoneShell" class="phone-shell">
      <div class="vp-wrap">
        <div class="vp-label">逻辑视口 1 · 俯视 (720×540)</div>
        <canvas id="topCanvas" width="360" height="270"></canvas>
      </div>
      <div class="vp-wrap">
        <div class="vp-label">逻辑视口 2 · 第一视角 (720×540 · 含白雾遮蔽)</div>
        <canvas id="fpvCanvas" width="360" height="270"></canvas>
      </div>
    </div>
  </div>
</div>

<div class="card controls">
  <label>方案：
    <select id="runSelect">
      <option value="fused">融合方案（视觉 + 航位 + ToF 绕柱）</option>
      <option value="baseline">纯视觉基线（白雾盲走撞柱）</option>
    </select>
  </label>
  <button id="playBtn" type="button">播放</button>
  <button id="stepBtn" type="button">单步 +1</button>
  <button id="resetBtn" type="button">重置</button>
  <input id="scrubber" type="range" min="0" max="100" value="0" />
  <span id="frameLabel" style="font-family:{MONO_STACK}; font-size:12px;">0 / 0</span>
</div>

<div class="stats">
  <div class="stat"><div class="k">裁判时钟 referee_time_s</div><div class="v" id="vRefT">0.00 s</div></div>
  <div class="stat"><div class="k">显示时钟 display_time_s</div><div class="v" id="vDispT">0.00 s</div></div>
  <div class="stat"><div class="k">车端视觉置信度</div><div class="v" id="vVis">1.00</div></div>
  <div class="stat"><div class="k">ToF 前向最小测距</div><div class="v" id="vTof">1.60 m</div></div>
  <div class="stat"><div class="k">车体距柱物理净距</div><div class="v" id="vClr">0.00 m</div></div>
  <div class="stat"><div class="k">正式计分 official_score</div><div class="v" id="vScore">null (未发布)</div></div>
</div>

<div class="events" id="eventsBox"></div>

<script>
const SIM_DATA = {json_blob};
let activeKey = "fused";
let frameIdx = 0;
let playing = false;
let lastTick = 0;

const refCanvas = document.getElementById("refCanvas");
const topCanvas = document.getElementById("topCanvas");
const fpvCanvas = document.getElementById("fpvCanvas");
const scrubber = document.getElementById("scrubber");
const playBtn = document.getElementById("playBtn");
const phoneShell = document.getElementById("phoneShell");

function activeRun() {{ return SIM_DATA.runs[activeKey]; }}

function syncControls() {{
  const run = activeRun();
  scrubber.max = String(Math.max(0, run.frames.length - 1));
  scrubber.value = String(frameIdx);
  document.getElementById("frameLabel").textContent = `${{frameIdx + 1}} / ${{run.frames.length}}`;
}}

function drawRef() {{
  const ctx = refCanvas.getContext("2d");
  const W = refCanvas.width, H = refCanvas.height;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = "#0f172a";
  ctx.fillRect(0, 0, W, H);

  const scale = Math.min((W - 40) / 3.4, (H - 40) / 2.6);
  const ox = (W - 3.2 * scale) / 2;
  const oy = (H - 2.4 * scale) / 2;
  const tx = wx => ox + wx * scale;
  const ty = wy => oy + (2.4 - wy) * scale;

  // Yellow tape outer
  ctx.fillStyle = "#facc15";
  ctx.fillRect(tx(-0.05), ty(2.45), 3.30 * scale, 2.50 * scale);
  // Blue floor inner
  ctx.fillStyle = "#1e40af";
  ctx.fillRect(tx(0), ty(2.40), 3.20 * scale, 2.40 * scale);

  // Road
  const pts = SIM_DATA.centerline;
  ctx.fillStyle = "#f8fafc";
  ctx.strokeStyle = "#0f172a";
  ctx.lineWidth = 2;
  ctx.beginPath();
  pts.forEach((p, i) => i === 0 ? ctx.moveTo(tx(p[4]), ty(p[5])) : ctx.lineTo(tx(p[4]), ty(p[5])));
  ctx.closePath();
  pts.forEach((p, i) => i === 0 ? ctx.moveTo(tx(p[2]), ty(p[3])) : ctx.lineTo(tx(p[2]), ty(p[3])));
  ctx.closePath();
  ctx.fill("evenodd");
  ctx.stroke();

  // Fog zone
  const fz = SIM_DATA.scene.fog_zones[0];
  const [fx0, fy0, fx1, fy1] = fz.outer_rect_m;
  const [cx0, cy0, cx1, cy1] = fz.core_rect_m;
  ctx.fillStyle = "rgba(226, 232, 240, 0.55)";
  ctx.fillRect(tx(fx0), ty(fy1), (fx1 - fx0) * scale, (fy1 - fy0) * scale);
  ctx.fillStyle = "rgba(255, 255, 255, 0.65)";
  ctx.fillRect(tx(cx0), ty(cy1), (cx1 - cx0) * scale, (cy1 - cy0) * scale);

  // Traversable terrain
  for (const tr of SIM_DATA.scene.traversable_terrain) {{
    if (tr.kind === "low_mound") {{
      ctx.fillStyle = "rgba(56, 189, 248, 0.45)";
      ctx.beginPath();
      ctx.arc(tx(tr.x_m), ty(tr.y_m), tr.radius_m * scale, 0, Math.PI * 2);
      ctx.fill();
    }} else {{
      const [mx0, my0, mx1, my1] = tr.rect_m;
      ctx.fillStyle = "rgba(34, 211, 238, 0.32)";
      ctx.fillRect(tx(mx0), ty(my1), (mx1 - mx0) * scale, (my1 - my0) * scale);
    }}
  }}

  // Physical cylinders
  for (const obs of SIM_DATA.scene.physical_obstacles) {{
    ctx.fillStyle = "#dc2626";
    ctx.beginPath();
    ctx.arc(tx(obs.x_m), ty(obs.y_m), obs.radius_m * scale, 0, Math.PI * 2);
    ctx.fill();
  }}

  // Trajectory up to frameIdx
  const run = activeRun();
  ctx.strokeStyle = activeKey === "fused" ? "#10b981" : "#f97316";
  ctx.lineWidth = 3;
  ctx.beginPath();
  for (let i = 0; i <= frameIdx; i++) {{
    const fr = run.frames[i];
    if (i === 0) ctx.moveTo(tx(fr.x), ty(fr.y));
    else ctx.lineTo(tx(fr.x), ty(fr.y));
  }}
  ctx.stroke();

  const cur = run.frames[frameIdx];
  // ToF rays
  const [sox, soy] = cur.sensor_origin;
  for (const r of cur.tof_rays) {{
    ctx.strokeStyle = r.hit ? "rgba(239, 68, 68, 0.9)" : "rgba(52, 211, 153, 0.35)";
    ctx.lineWidth = r.hit ? 1.8 : 1;
    ctx.beginPath();
    ctx.moveTo(tx(sox), ty(soy));
    ctx.lineTo(tx(r.hx), ty(r.hy));
    ctx.stroke();
  }}

  // Vehicle OBB
  ctx.fillStyle = activeKey === "fused" ? "rgba(16,185,129,0.85)" : "rgba(249,115,22,0.85)";
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  cur.obb.forEach((p, idx) => idx === 0 ? ctx.moveTo(tx(p[0]), ty(p[1])) : ctx.lineTo(tx(p[0]), ty(p[1])));
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
}}

function drawPhone() {{
  const cur = activeRun().frames[frameIdx];
  const pts = SIM_DATA.centerline;
  // Top viewport (car-centered rotated view using delayed display pose)
  {{
    const ctx = topCanvas.getContext("2d");
    const W = topCanvas.width, H = topCanvas.height;
    ctx.fillStyle = "#1e40af";
    ctx.fillRect(0, 0, W, H);
    ctx.save();
    ctx.translate(W / 2, H * 0.62);
    ctx.rotate(cur.display_yaw - Math.PI / 2);
    const scale = 170;
    const toLocal = (wx, wy) => [(wx - cur.display_x) * scale, -(wy - cur.display_y) * scale];
    ctx.fillStyle = "#f8fafc";
    ctx.strokeStyle = "#0f172a";
    ctx.lineWidth = 2;
    ctx.beginPath();
    pts.forEach((p, i) => {{
      const [lx, ly] = toLocal(p[4], p[5]);
      i === 0 ? ctx.moveTo(lx, ly) : ctx.lineTo(lx, ly);
    }});
    ctx.closePath();
    pts.forEach((p, i) => {{
      const [lx, ly] = toLocal(p[2], p[3]);
      i === 0 ? ctx.moveTo(lx, ly) : ctx.lineTo(lx, ly);
    }});
    ctx.closePath();
    ctx.fill("evenodd");
    ctx.stroke();
    ctx.restore();

    ctx.fillStyle = "#22c55e";
    ctx.fillRect(W / 2 - 14, H * 0.62 - 18, 28, 36);
    if (cur.display_fog_alpha > 0.01) {{
      ctx.fillStyle = `rgba(248, 250, 252, ${{cur.display_fog_alpha}})`;
      ctx.fillRect(0, 0, W, H);
    }}
  }}

  // First-person viewport (project road centerline ahead + whiteout fog)
  {{
    const ctx = fpvCanvas.getContext("2d");
    const W = fpvCanvas.width, H = fpvCanvas.height;
    ctx.fillStyle = "#cbd5e1";
    ctx.fillRect(0, 0, W, H * 0.36);
    ctx.fillStyle = "#1e3a8a";
    ctx.fillRect(0, H * 0.36, W, H * 0.64);

    // Simple pinhole projection of road ahead from delayed display pose
    const camH = 0.11;
    const fx = 280, fy = 260, cy = H * 0.36;
    const cosY = Math.cos(cur.display_yaw), sinY = Math.sin(cur.display_yaw);
    const proj = (wx, wy) => {{
      const dx = wx - cur.display_x, dy = wy - cur.display_y;
      const forward = dx * cosY + dy * sinY;
      const left = -dx * sinY + dy * cosY;
      if (forward <= 0.14 || forward > 1.8) return null;
      return [W / 2 - (left / forward) * fx, cy + (camH / forward) * fy];
    }};

    for (let i = 0; i < pts.length - 1; i++) {{
      const a = pts[i], b = pts[i + 1];
      const p1 = proj(a[2], a[3]), p2 = proj(a[4], a[5]);
      const p3 = proj(b[4], b[5]), p4 = proj(b[2], b[3]);
      if (p1 && p2 && p3 && p4) {{
        ctx.fillStyle = "#ffffff";
        ctx.beginPath();
        ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]);
        ctx.lineTo(p3[0], p3[1]); ctx.lineTo(p4[0], p4[1]);
        ctx.closePath();
        ctx.fill();
      }}
    }}

    if (cur.display_fog_alpha > 0.01) {{
      ctx.fillStyle = `rgba(248, 250, 252, ${{cur.display_fog_alpha}})`;
      ctx.fillRect(0, 0, W, H);
    }}
  }}
}}

function render() {{
  const run = activeRun();
  const cur = run.frames[frameIdx];
  drawRef();
  drawPhone();
  syncControls();
  document.getElementById("stateBadge").textContent = cur.ctrl_state;
  document.getElementById("vRefT").textContent = cur.referee_time_s.toFixed(2) + " s";
  document.getElementById("vDispT").textContent = cur.display_time_s.toFixed(2) + " s";
  document.getElementById("vVis").textContent = cur.display_visual_confidence.toFixed(2);
  document.getElementById("vTof").textContent = cur.min_front_tof_m.toFixed(2) + " m";
  document.getElementById("vClr").textContent = cur.min_cylinder_clearance_m.toFixed(3) + " m";

  const box = document.getElementById("eventsBox");
  box.innerHTML = run.events.map(ev => {{
    const active = Math.abs(ev.referee_time_s - cur.referee_time_s) <= 0.15 ? "active" : "";
    return `<div class="ev-row ${{active}}"><span>t_ref=${{ev.referee_time_s.toFixed(2)}}s</span><span>t_disp=${{ev.display_time_s.toFixed(2)}}s</span><span>${{ev.event_type}}</span><span>${{JSON.stringify(ev.detail)}}</span></div>`;
  }}).join("");
}}

function loop(ts) {{
  if (playing) {{
    if (ts - lastTick >= 30) {{
      lastTick = ts;
      const run = activeRun();
      if (frameIdx < run.frames.length - 1) {{
        frameIdx++;
        render();
      }} else {{
        playing = false;
        playBtn.textContent = "播放";
      }}
    }}
    requestAnimationFrame(loop);
  }}
}}

playBtn.addEventListener("click", () => {{
  playing = !playing;
  playBtn.textContent = playing ? "暂停" : "播放";
  if (playing) requestAnimationFrame(loop);
}});
document.getElementById("stepBtn").addEventListener("click", () => {{
  playing = false; playBtn.textContent = "播放";
  if (frameIdx < activeRun().frames.length - 1) {{ frameIdx++; render(); }}
}});
document.getElementById("resetBtn").addEventListener("click", () => {{
  playing = false; playBtn.textContent = "播放";
  frameIdx = 0; render();
}});
scrubber.addEventListener("input", e => {{
  playing = false; playBtn.textContent = "播放";
  frameIdx = Number(e.target.value); render();
}});
document.getElementById("runSelect").addEventListener("change", e => {{
  playing = false; playBtn.textContent = "播放";
  activeKey = e.target.value; frameIdx = 0; render();
}});
document.getElementById("layoutBtn").addEventListener("click", () => {{
  phoneShell.classList.toggle("landscape");
}});

render();
</script>
</body>
</html>
"""


def main() -> None:
    scene21 = json.loads((SCENES_DIR / "21_oval.json").read_text(encoding="utf-8"))
    pts21 = load_centerline(SAMPLES_DIR / "21_oval.csv")
    scene22 = json.loads((SCENES_DIR / "22_fog_lab.json").read_text(encoding="utf-8"))
    pts22 = load_centerline(SAMPLES_DIR / "22_fog_lab.csv")

    res_base = simulate_run(scene22, pts22, mode="baseline_vision_only")
    res_fused = simulate_run(scene22, pts22, mode="fused_vision_tof_imu")

    (SAMPLES_DIR / "demo_fog_baseline.json").write_text(
        json.dumps(res_base, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    (SAMPLES_DIR / "demo_fog_fused.json").write_text(
        json.dumps(res_fused, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )

    (SAMPLES_DIR / "fig_21_oval.svg").write_text(build_fig_21_oval(scene21, pts21), encoding="utf-8")
    (SAMPLES_DIR / "fig_22_fog_demo.svg").write_text(
        build_fig_22_fog_demo(scene22, pts22, res_base, res_fused), encoding="utf-8"
    )
    (SAMPLES_DIR / "fig_22_dual_views.svg").write_text(
        build_fig_22_dual_views(scene22, pts22, res_fused), encoding="utf-8"
    )
    (SAMPLES_DIR / "fig_22_telemetry.svg").write_text(
        build_fig_22_telemetry(res_base, res_fused), encoding="utf-8"
    )
    (TOOLS_DIR / "viewer_22_fog.html").write_text(
        build_offline_viewer(scene22, pts22, res_base, res_fused), encoding="utf-8"
    )

    print("Baseline metrics:", json.dumps(res_base["metrics"], ensure_ascii=False))
    print("Fused metrics:   ", json.dumps(res_fused["metrics"], ensure_ascii=False))
    print("[OK] Generated 2 JSON replays, 4 SVG figures, and tools/viewer_22_fog.html")


if __name__ == "__main__":
    main()
