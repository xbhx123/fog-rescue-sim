"""High-precision 2D geometry helpers for competition referee audits."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from backend.schema.coords import wrap_angle

Rect = tuple[float, float, float, float]  # (x0, y0, x1, y1)
Point = tuple[float, float]


def polygon_area(poly: list[Point]) -> float:
    """Compute unsigned area of a simple 2D polygon using the shoelace formula."""
    n = len(poly)
    if n < 3:
        return 0.0
    acc = 0.0
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        acc += x0 * y1 - x1 * y0
    return 0.5 * abs(acc)


def _clip_half_plane(poly: list[Point], inside_fn, intersect_fn) -> list[Point]:
    if not poly:
        return []
    out: list[Point] = []
    prev = poly[-1]
    prev_in = inside_fn(prev)
    for curr in poly:
        curr_in = inside_fn(curr)
        if curr_in:
            if not prev_in:
                out.append(intersect_fn(prev, curr))
            out.append(curr)
        elif prev_in:
            out.append(intersect_fn(prev, curr))
        prev = curr
        prev_in = curr_in
    return out


def polygon_clip_rect(poly: list[Point], rect: Rect) -> list[Point]:
    """Exact Sutherland-Hodgman clipping of a polygon against axis-aligned rect."""
    x0, y0, x1, y1 = rect
    out = list(poly)

    def interp_x(a: Point, b: Point, x_edge: float) -> Point:
        dx = b[0] - a[0]
        t = 0.0 if abs(dx) < 1e-12 else (x_edge - a[0]) / dx
        return (x_edge, a[1] + t * (b[1] - a[1]))

    def interp_y(a: Point, b: Point, y_edge: float) -> Point:
        dy = b[1] - a[1]
        t = 0.0 if abs(dy) < 1e-12 else (y_edge - a[1]) / dy
        return (a[0] + t * (b[0] - a[0]), y_edge)

    out = _clip_half_plane(out, lambda p: p[0] >= x0, lambda a, b: interp_x(a, b, x0))
    out = _clip_half_plane(out, lambda p: p[0] <= x1, lambda a, b: interp_x(a, b, x1))
    out = _clip_half_plane(out, lambda p: p[1] >= y0, lambda a, b: interp_y(a, b, y0))
    out = _clip_half_plane(out, lambda p: p[1] <= y1, lambda a, b: interp_y(a, b, y1))
    return out


def obb_rect_containment(obb: list[Point], rect: Rect) -> dict[str, Any]:
    """Compute exact area containment, corner compliance and protrusion of an OBB in a rect."""
    x0, y0, x1, y1 = rect
    total = polygon_area(obb)
    if total <= 1e-9 or not obb:
        return {
            "inside_ratio": 0.0,
            "all_corners_inside": False,
            "max_protrusion_m": 0.0,
            "center_offset_x_m": 0.0,
            "center_offset_y_m": 0.0,
        }
    clipped = polygon_clip_rect(obb, rect)
    inside_area = polygon_area(clipped)
    ratio = max(0.0, min(1.0, inside_area / total))

    max_prot = 0.0
    all_in = True
    for px, py in obb:
        dx = max(x0 - px, 0.0, px - x1)
        dy = max(y0 - py, 0.0, py - y1)
        prot = math.hypot(dx, dy)
        if prot > 1e-6:
            all_in = False
        if prot > max_prot:
            max_prot = prot

    cx = sum(p[0] for p in obb) / len(obb)
    cy = sum(p[1] for p in obb) / len(obb)
    rcx = 0.5 * (x0 + x1)
    rcy = 0.5 * (y0 + y1)
    return {
        "inside_ratio": ratio,
        "all_corners_inside": all_in,
        "max_protrusion_m": max_prot,
        "center_offset_x_m": cx - rcx,
        "center_offset_y_m": cy - rcy,
    }


def bay_heading_metrics(yaw_rad: float, bay_inward_yaw: float = -0.5 * math.pi) -> dict[str, Any]:
    """Classify forward/reverse/skewed parking orientation and angular error to nearest axis."""
    err_fwd = abs(wrap_angle(yaw_rad - bay_inward_yaw))
    err_rev = abs(wrap_angle(yaw_rad - (bay_inward_yaw + math.pi)))
    tol = math.radians(30.0)
    if err_fwd <= tol:
        mode = "forward"
        err_deg = math.degrees(err_fwd)
    elif err_rev <= tol:
        mode = "reverse"
        err_deg = math.degrees(err_rev)
    else:
        mode = "skewed"
        err_deg = math.degrees(min(err_fwd, err_rev))
    return {
        "actual_park_mode": mode,
        "heading_error_deg": err_deg,
    }


def wheel_contact_points(
    x: float,
    y: float,
    yaw: float,
    wheelbase_m: float,
    track_width_m: float,
) -> list[Point]:
    """Return world XY coordinates of [FL, FR, RL, RR] wheel contact patches."""
    c, s = math.cos(yaw), math.sin(yaw)
    ht = 0.5 * track_width_m
    local = [
        (wheelbase_m, ht),   # FL
        (wheelbase_m, -ht),  # FR
        (0.0, ht),           # RL
        (0.0, -ht),          # RR
    ]
    return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local]


def obb_clearance_to_circle(
    x: float,
    y: float,
    yaw: float,
    rear_overhang_m: float,
    front_extent_m: float,
    half_width_m: float,
    cx: float,
    cy: float,
    radius_m: float,
) -> float:
    """Exact signed clearance from rear-axle-referenced OBB to a 2D circle."""
    dx = cx - x
    dy = cy - y
    c, s = math.cos(yaw), math.sin(yaw)
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    clamped_x = max(-rear_overhang_m, min(front_extent_m, lx))
    clamped_y = max(-half_width_m, min(half_width_m, ly))
    return math.hypot(lx - clamped_x, ly - clamped_y) - radius_m


def _dist_point_to_seg(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    len2 = vx * vx + vy * vy
    if len2 < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / len2))
    proj_x = ax + t * vx
    proj_y = ay + t * vy
    return math.hypot(px - proj_x, py - proj_y)


def _dist_point_to_rect(px: float, py: float, rect: Rect) -> float:
    x0, y0, x1, y1 = rect
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


@dataclass(slots=True)
class StaticPostCollider:
    id: str
    label: str
    x_m: float
    y_m: float
    radius_m: float


def collect_static_posts(
    track: dict[str, Any],
    qr_boards: list[dict[str, Any]] | None = None,
) -> list[StaticPostCollider]:
    """Collect physical rigid sign and gate posts matching the 3D scene."""
    posts: list[StaticPostCollider] = []
    markings = track.get("markings", {})

    for idx, gate in enumerate(markings.get("fog_gates", [])):
        cx = float(gate["x_m"])
        cy = float(gate["y_m"])
        wgate = float(gate.get("width_m", 0.30))
        if wgate <= 0.0:
            wgate = 0.30
        yaw = float(gate.get("yaw_rad", 0.0))
        s, co = math.sin(yaw), math.cos(yaw)
        lx, ly = -s * (0.5 * wgate), co * (0.5 * wgate)
        label = str(gate.get("label", f"雾门 {idx + 1}"))
        posts.append(StaticPostCollider(f"fog_gate_{idx}_l", f"{label}(左柱)", cx - lx, cy - ly, 0.015))
        posts.append(StaticPostCollider(f"fog_gate_{idx}_r", f"{label}(右柱)", cx + lx, cy + ly, 0.015))

    pmeta = track.get("parking_meta", {})
    for bay in track.get("parking_bays", []):
        sy = float(bay.get("sign_y_m", pmeta.get("sign_y_m", float(bay["y0_m"]) - 0.05)))
        posts.append(
            StaticPostCollider(
                f"bay_sign_{bay.get('id', bay.get('label', ''))}",
                f"车位牌 {bay.get('label', '')}",
                float(bay["center_x_m"]),
                sy,
                0.010,
            )
        )

    side_bays = track.get("side_bays", [])
    if side_bays:
        smeta = track.get("side_bays_meta", {})
        if "sign_pos_m" in smeta and len(smeta["sign_pos_m"]) >= 2:
            sx, sy = float(smeta["sign_pos_m"][0]), float(smeta["sign_pos_m"][1])
        else:
            x_max = max(float(b["x1_m"]) for b in side_bays)
            y_min = min(float(b["y0_m"]) for b in side_bays)
            y_max = max(float(b["y1_m"]) for b in side_bays)
            sx, sy = x_max + 0.05, 0.5 * (y_min + y_max)
        posts.append(StaticPostCollider("side_sign_AB", "侧车位牌 AB", sx, sy, 0.010))

    for ts in markings.get("traffic_signs", []):
        posts.append(
            StaticPostCollider(
                str(ts.get("id", "traffic_sign")),
                str(ts.get("label", "交通标志牌")),
                float(ts["x_m"]),
                float(ts["y_m"]),
                0.010,
            )
        )

    for sm in markings.get("sign_markers", []):
        kind = str(sm.get("kind", ""))
        if "red" in kind:
            posts.append(
                StaticPostCollider(
                    str(sm.get("id", "red_sign")),
                    str(sm.get("label", "红牌")),
                    float(sm["x_m"]),
                    float(sm["y_m"]),
                    0.010,
                )
            )
        elif qr_boards is None:
            posts.append(
                StaticPostCollider(
                    str(sm.get("id", "qr_sign")),
                    str(sm.get("label", "二维码牌")),
                    float(sm["x_m"]),
                    float(sm["y_m"]),
                    0.010,
                )
            )

    if qr_boards is not None:
        for b in qr_boards:
            if not b.get("enabled", True):
                continue
            posts.append(
                StaticPostCollider(
                    f"qr_{b.get('id', 'board')}",
                    str(b.get("name", "二维码牌")),
                    float(b["x_m"]),
                    float(b["y_m"]),
                    0.010,
                )
            )

    return posts


class TrackRoadSurface:
    """Precomputed exact polyline-segment distance model for track-keeping checks."""

    def __init__(self, sampled_track: dict[str, Any]) -> None:
        self.segments: list[tuple[float, float, float, float, float, float]] = []
        for road in sampled_track.get("roads", []):
            hw = 0.5 * float(road["width_m"])
            bw = float(road.get("border_width_m", 0.012))
            pts = road.get("points", [])
            for i in range(len(pts) - 1):
                p0, p1 = pts[i], pts[i + 1]
                self.segments.append((float(p0["x"]), float(p0["y"]), float(p1["x"]), float(p1["y"]), hw, bw))
        self.bay_rects: list[tuple[Rect, float]] = []
        pm_bw = float(sampled_track.get("parking_meta", {}).get("border_width_m", 0.012))
        for b in sampled_track.get("parking_bays", []):
            self.bay_rects.append(((float(b["x0_m"]), float(b["y0_m"]), float(b["x1_m"]), float(b["y1_m"])), pm_bw))
        sm_bw = float(sampled_track.get("side_bays_meta", {}).get("border_width_m", 0.012))
        for b in sampled_track.get("side_bays", []):
            self.bay_rects.append(((float(b["x0_m"]), float(b["y0_m"]), float(b["x1_m"]), float(b["y1_m"])), sm_bw))

    def point_signed_excursion(self, px: float, py: float) -> tuple[float, bool]:
        """Return (excursion_m, on_border) relative to white surface and black border."""
        best_exc = float("inf")
        on_border = False
        for ax, ay, bx, by, hw, bw in self.segments:
            d = _dist_point_to_seg(px, py, ax, ay, bx, by)
            if d <= hw:
                return 0.0, False
            if d <= hw + bw:
                best_exc = 0.0
                on_border = True
            else:
                exc = d - (hw + bw)
                if exc < best_exc:
                    best_exc = exc
        for rect, bw in self.bay_rects:
            d = _dist_point_to_rect(px, py, rect)
            if d <= 0.0:
                return 0.0, False
            if d <= bw:
                best_exc = 0.0
                on_border = True
            else:
                exc = d - bw
                if exc < best_exc:
                    best_exc = exc
        if best_exc == float("inf"):
            return 0.0, False
        return best_exc, on_border
