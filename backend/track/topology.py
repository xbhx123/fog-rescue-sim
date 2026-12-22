"""Parametric multi-branch track topology generator and geometric validator.

Supports:
- rounded_loop: closed polygon vertices with per-corner arc fillets
- polyline_branch: open polyline vertices with corner fillets joining main loop
- parking_bays: side-by-side numbered bays opening onto a road edge
- road_markings & zone_hints: arrows, checkerboard start/finish, crosswalk, reference zones
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from backend.schema.coords import wrap_angle


def _sample_polyline_with_fillets(
    vertices: list[list[float]],
    radii: list[float],
    half_width: float,
    closed: bool,
    step_m: float = 0.02,
) -> tuple[list[dict[str, float]], float]:
    """Generate dense centerline + left/right edge points with circular corner fillets."""
    n = len(vertices)
    assert n >= 2
    corner_indices = range(n) if closed else range(1, n - 1)

    # Precompute entry/exit tangent points and arc metadata per corner
    corners: dict[int, dict[str, Any]] = {}
    for i in corner_indices:
        p_prev = vertices[(i - 1) % n]
        p_curr = vertices[i]
        p_next = vertices[(i + 1) % n]

        v_in = (p_curr[0] - p_prev[0], p_curr[1] - p_prev[1])
        v_out = (p_next[0] - p_curr[0], p_next[1] - p_curr[1])
        len_in = math.hypot(*v_in)
        len_out = math.hypot(*v_out)
        u_in = (v_in[0] / len_in, v_in[1] / len_in)
        u_out = (v_out[0] / len_out, v_out[1] / len_out)

        dot = max(-0.9999, min(0.9999, -(u_in[0] * u_out[0] + u_in[1] * u_out[1])))
        alpha = math.acos(dot)  # interior angle between segments
        r = radii[i] if i < len(radii) else radii[-1]
        tan_dist = r / max(1e-6, math.tan(0.5 * alpha))

        t_in = (p_curr[0] - tan_dist * u_in[0], p_curr[1] - tan_dist * u_in[1])
        t_out = (p_curr[0] + tan_dist * u_out[0], p_curr[1] + tan_dist * u_out[1])

        cross = u_in[0] * u_out[1] - u_in[1] * u_out[0]
        turn_sign = 1.0 if cross >= 0.0 else -1.0
        # Inward normal from u_in pointing to arc center
        n_in = (-turn_sign * u_in[1], turn_sign * u_in[0])
        center = (t_in[0] + r * n_in[0], t_in[1] + r * n_in[1])
        a0 = math.atan2(t_in[1] - center[1], t_in[0] - center[0])
        a1 = math.atan2(t_out[1] - center[1], t_out[0] - center[0])
        da = wrap_angle(a1 - a0)
        if turn_sign > 0 and da < 0:
            da += 2.0 * math.pi
        elif turn_sign < 0 and da > 0:
            da -= 2.0 * math.pi

        corners[i] = {
            "t_in": t_in,
            "t_out": t_out,
            "center": center,
            "r": r,
            "a0": a0,
            "da": da,
            "turn_sign": turn_sign,
        }

    pts: list[dict[str, float]] = []
    s_acc = 0.0

    def add_pt(x: float, y: float, heading: float, curvature: float) -> None:
        nx = -math.sin(heading)
        ny = math.cos(heading)
        pts.append(
            {
                "s": round(s_acc, 5),
                "x": round(x, 5),
                "y": round(y, 5),
                "heading": round(heading, 5),
                "curvature": round(curvature, 5),
                "lx": round(x + half_width * nx, 5),
                "ly": round(y + half_width * ny, 5),
                "rx": round(x - half_width * nx, 5),
                "ry": round(y - half_width * ny, 5),
            }
        )

    def add_straight(p0: tuple[float, float], p1: tuple[float, float], include_end: bool = False) -> None:
        nonlocal s_acc
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-6:
            return
        heading = math.atan2(dy, dx)
        steps = max(1, math.ceil(seg_len / step_m))
        ds = seg_len / steps
        end_k = steps + 1 if include_end else steps
        for k in range(end_k):
            t = k / steps
            add_pt(p0[0] + t * dx, p0[1] + t * dy, heading, 0.0)
            if k < steps:
                s_acc += ds

    def add_arc(cinfo: dict[str, Any]) -> None:
        nonlocal s_acc
        r = cinfo["r"]
        da = cinfo["da"]
        arc_len = abs(da) * r
        steps = max(2, math.ceil(arc_len / step_m))
        ds = arc_len / steps
        cx, cy = cinfo["center"]
        a0 = cinfo["a0"]
        sign = cinfo["turn_sign"]
        curv = sign / r
        for k in range(steps):
            ang = a0 + (k / steps) * da
            x = cx + r * math.cos(ang)
            y = cy + r * math.sin(ang)
            heading = wrap_angle(ang + sign * 0.5 * math.pi)
            add_pt(x, y, heading, curv)
            s_acc += ds

    if closed:
        for i in range(n):
            c_curr = corners[i]
            c_next = corners[(i + 1) % n]
            add_arc(c_curr)
            add_straight(c_curr["t_out"], c_next["t_in"], include_end=False)
        # Close smoothly at first point
        first = pts[0]
        add_pt(first["x"], first["y"], first["heading"], first["curvature"])
    else:
        for i in range(n - 1):
            p_start = tuple(vertices[0]) if i == 0 else corners[i]["t_out"]
            p_end = tuple(vertices[-1]) if i == n - 2 else corners[i + 1]["t_in"]
            if i > 0:
                add_arc(corners[i])
            add_straight(p_start, p_end, include_end=(i == n - 2))

    return pts, round(s_acc, 5)


class TrackSampler:
    """Samples raw track_v1.json definitions into road polylines, bays, and markings."""

    @staticmethod
    def build(raw: dict[str, Any]) -> dict[str, Any]:
        roads_out: list[dict[str, Any]] = []
        for road in raw["roads"]:
            hw = float(road["width_m"]) * 0.5
            pts, length_m = _sample_polyline_with_fillets(
                vertices=road["vertices_m"],
                radii=road["corner_radii_m"],
                half_width=hw,
                closed=(road["kind"] == "rounded_loop"),
                step_m=0.012,
            )
            roads_out.append(
                {
                    "id": road["id"],
                    "label": road.get("label", road["id"]),
                    "kind": road["kind"],
                    "width_m": float(road["width_m"]),
                    "border_width_m": float(road.get("border_width_m", 0.018)),
                    "closed": road["kind"] == "rounded_loop",
                    "length_m": length_m,
                    "points": pts,
                }
            )

        bays_out: list[dict[str, Any]] = []
        bcfg = raw["parking_bays"]
        bx0 = float(bcfg["x_start_m"])
        y_open = float(bcfg["y_open_m"])
        bw = float(bcfg["bay_width_m"])
        bd = float(bcfg["bay_depth_m"])
        direction = float(bcfg.get("extend_dir_y", -1))
        sign_y = float(bcfg.get("sign_y_m", y_open + direction * bd - 0.05))
        for idx, bay_label in enumerate(bcfg["labels"]):
            x0 = bx0 + idx * bw
            x1 = x0 + bw
            y_far = y_open + direction * bd
            y0, y1 = min(y_open, y_far), max(y_open, y_far)
            bays_out.append(
                {
                    "id": f"bay_{bay_label}",
                    "label": str(bay_label),
                    "x0_m": round(x0, 4),
                    "x1_m": round(x1, 4),
                    "y0_m": round(y0, 4),
                    "y1_m": round(y1, 4),
                    "y_open_m": round(y_open, 4),
                    "sign_y_m": round(sign_y, 4),
                    "center_x_m": round(0.5 * (x0 + x1), 4),
                    "center_y_m": round(0.5 * (y0 + y1), 4),
                    "width_m": bw,
                    "depth_m": bd,
                }
            )

        side_bays_out: list[dict[str, Any]] = []
        scfg = raw.get("side_bays")
        if scfg:
            sx_open = float(scfg["x_open_m"])
            sy0 = float(scfg["y_start_m"])
            sbw = float(scfg["bay_width_m"])
            sbd = float(scfg["bay_depth_m"])
            sdir = float(scfg.get("extend_dir_x", 1))
            for idx, s_label in enumerate(scfg["labels"]):
                y0 = sy0 + idx * sbw
                y1 = y0 + sbw
                x_far = sx_open + sdir * sbd
                x0, x1 = min(sx_open, x_far), max(sx_open, x_far)
                side_bays_out.append(
                    {
                        "id": f"side_bay_{s_label}",
                        "label": str(s_label),
                        "x0_m": round(x0, 4),
                        "x1_m": round(x1, 4),
                        "y0_m": round(y0, 4),
                        "y1_m": round(y1, 4),
                        "x_open_m": round(sx_open, 4),
                        "center_x_m": round(0.5 * (x0 + x1), 4),
                        "center_y_m": round(0.5 * (y0 + y1), 4),
                        "width_m": sbw,
                        "depth_m": sbd,
                    }
                )

        return {
            "schema_version": raw["schema_version"],
            "track_id": raw["track_id"],
            "title": raw["title"],
            "arena": raw["arena"],
            "roads": roads_out,
            "parking_bays": bays_out,
            "parking_meta": bcfg,
            "side_bays": side_bays_out,
            "side_bays_meta": scfg or {},
            "markings": raw.get("markings", {}),
            "fog_obstacles": raw.get("fog_obstacles", []),
            "bumpy_zones": raw.get("bumpy_zones", []),
            "low_mounds": raw.get("low_mounds", []),
            "pedestrians": raw.get("pedestrians", []),
            "zone_hints": raw.get("zone_hints", []),
            "spawn_points": raw.get("spawn_points", []),
        }


def validate_track_topology(
    sampled: dict[str, Any],
    max_vehicle_side_m: float = 0.30,
    min_turn_radius_m: float = 0.288,
) -> dict[str, Any]:
    """Validate arena inner bounds [0, W] x [0, H], road widths, radii, and parking bays."""
    w = float(sampled["arena"]["inner_width_m"])
    h = float(sampled["arena"]["inner_height_m"])
    errors: list[str] = []

    min_x, max_x = float("inf"), float("-inf")
    min_y, max_y = float("inf"), float("-inf")
    min_width = float("inf")
    min_radius = float("inf")

    for road in sampled["roads"]:
        rw = float(road["width_m"])
        bw = float(road["border_width_m"])
        min_width = min(min_width, rw)
        if rw < max_vehicle_side_m - 1e-6:
            errors.append(f"Road {road['id']} width {rw:.3f}m < max vehicle side {max_vehicle_side_m:.3f}m")

        for p in road["points"]:
            curv = abs(float(p["curvature"]))
            if curv > 1e-5:
                r = 1.0 / curv
                min_radius = min(min_radius, r)
                if r < min_turn_radius_m:
                    errors.append(f"Road {road['id']} radius {r:.3f}m < min Ackermann radius {min_turn_radius_m:.3f}m")
            for ex, ey in ((p["lx"], p["ly"]), (p["rx"], p["ry"])):
                min_x = min(min_x, ex - bw)
                max_x = max(max_x, ex + bw)
                min_y = min(min_y, ey - bw)
                max_y = max(max_y, ey + bw)
                if ex - bw < 0.0 or ex + bw > w or ey - bw < 0.0 or ey + bw > h:
                    errors.append(f"Road {road['id']} edge ({ex:.3f}, {ey:.3f}) + border exceeds [0,{w}]x[0,{h}]")
                    break
            if errors:
                break

    bays = sampled["parking_bays"]
    bay_bw = float(sampled["parking_meta"].get("border_width_m", 0.018))
    for i, b in enumerate(bays):
        if b["width_m"] <= 0.22 or b["depth_m"] <= 0.28:
            errors.append(f"Bay {b['id']} too small for 0.28x0.22m car")
        if b["x0_m"] - bay_bw < 0.0 or b["x1_m"] + bay_bw > w or b["y0_m"] - bay_bw < 0.0 or b["y1_m"] + bay_bw > h:
            errors.append(f"Bay {b['id']} exceeds arena inner bounds")
        for j in range(i + 1, len(bays)):
            b2 = bays[j]
            ox = min(b["x1_m"], b2["x1_m"]) - max(b["x0_m"], b2["x0_m"])
            oy = min(b["y1_m"], b2["y1_m"]) - max(b["y0_m"], b2["y0_m"])
            if ox > 1e-4 and oy > 1e-4:
                errors.append(f"Bays {b['id']} and {b2['id']} overlap")

    side_bays = sampled.get("side_bays", [])
    sb_bw = float(sampled.get("side_bays_meta", {}).get("border_width_m", 0.015))
    for i, sb in enumerate(side_bays):
        if sb["x0_m"] - sb_bw < 0.0 or sb["x1_m"] + sb_bw > w or sb["y0_m"] - sb_bw < 0.0 or sb["y1_m"] + sb_bw > h:
            errors.append(f"Side bay {sb['id']} exceeds arena inner bounds")
        for j in range(i + 1, len(side_bays)):
            sb2 = side_bays[j]
            ox = min(sb["x1_m"], sb2["x1_m"]) - max(sb["x0_m"], sb2["x0_m"])
            oy = min(sb["y1_m"], sb2["y1_m"]) - max(sb["y0_m"], sb2["y0_m"])
            if ox > 1e-4 and oy > 1e-4:
                errors.append(f"Side bays {sb['id']} and {sb2['id']} overlap")

    fog_obstacles = sampled.get("fog_obstacles", [])
    for obs in fog_obstacles:
        ox, oy, r = float(obs["x_m"]), float(obs["y_m"]), float(obs["radius_m"])
        if ox - r < 0.0 or ox + r > w or oy - r < 0.0 or oy + r > h:
            errors.append(f"Fog obstacle {obs.get('id')} exceeds arena inner bounds")

    bumpy_zones = sampled.get("bumpy_zones", [])
    for bz in bumpy_zones:
        bx, by = float(bz["x_m"]), float(bz["y_m"])
        hl, hw = 0.5 * float(bz["length_m"]), 0.5 * float(bz["width_m"])
        ang = float(bz.get("yaw_rad", 0.0))
        ca, sa = abs(math.cos(ang)), abs(math.sin(ang))
        ex = hl * ca + hw * sa
        ey = hl * sa + hw * ca
        if bx - ex < 0.0 or bx + ex > w or by - ey < 0.0 or by + ey > h:
            errors.append(f"Bumpy zone {bz.get('id')} exceeds arena inner bounds")

    low_mounds = sampled.get("low_mounds", [])
    for md in low_mounds:
        mx, my, r = float(md["x_m"]), float(md["y_m"]), float(md["radius_m"])
        if mx - r < 0.0 or mx + r > w or my - r < 0.0 or my + r > h:
            errors.append(f"Low mound {md.get('id')} exceeds arena inner bounds")

    pedestrians = sampled.get("pedestrians", [])
    for ped in pedestrians:
        sx, ex, py, r = (
            float(ped["start_x_m"]),
            float(ped["end_x_m"]),
            float(ped["y_m"]),
            float(ped["radius_m"]),
        )
        for px in (sx, ex):
            if px - r < 0.0 or px + r > w or py - r < 0.0 or py + r > h:
                errors.append(f"Pedestrian {ped.get('id')} point ({px:.3f},{py:.3f}) exceeds arena inner bounds")

    return {
        "valid": len(errors) == 0,
        "errors": errors,
        "outer_envelope_m": {
            "min_x": round(min_x, 4),
            "max_x": round(max_x, 4),
            "min_y": round(min_y, 4),
            "max_y": round(max_y, 4),
        },
        "min_road_width_m": round(min_width, 4),
        "min_curve_radius_m": round(min_radius, 4) if min_radius < float("inf") else None,
        "bay_count": len(bays),
        "side_bay_count": len(side_bays),
        "fog_obstacle_count": len(fog_obstacles),
        "bumpy_zone_count": len(bumpy_zones),
        "low_mound_count": len(low_mounds),
        "pedestrian_count": len(pedestrians),
    }


def load_and_build_track(path: Path) -> tuple[dict[str, Any], dict[str, Any]]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    sampled = TrackSampler.build(raw)
    validation = validate_track_topology(sampled)
    return sampled, validation
