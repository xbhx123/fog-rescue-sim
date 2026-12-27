"""Video-aligned 7-stage Ackermann demo autopilot matching official F14 / V01 / V02."""

from __future__ import annotations

import math
from typing import Any

from backend.agents.base import BaseAgent, register_agent
from backend.schema.coords import wrap_angle
from backend.schema.models import ControlCommand


@register_agent
class DemoAutopilotAgent(BaseAgent):
    agent_id = "demo_autopilot"
    display_name = "视频同款自动驾驶（F14/V02 全流程）"
    description = "按官方 F14/V02 演示路线顺序自主行驶：左上入弯穿雾 → 右外直道 → 底直道红牌/QR → 内下支路 → A B 竖道 → 车位通道 → 前向左转入库并完成停靠倒计时。"

    def __init__(self, wheelbase_m: float = 0.200, max_steer_deg: float = 23.79) -> None:
        self.wheelbase_m = wheelbase_m
        self.max_steer_deg = max_steer_deg
        self.target_bay_label = "4"
        self.waypoints: list[dict[str, Any]] = []
        self._segments: list[tuple[int, int, bool]] = []
        self.total_length_m = 1.0
        self.reset()

    def reset(self) -> None:
        self._wp_cursor = 0
        self._seg_idx = 0
        self._parked = False

    def build_route(self, sampled_track: dict[str, Any], target_bay: str = "4") -> list[dict[str, Any]]:
        """Dynamically build the 7-stage F14/V02 route from sampled track geometry."""
        self.target_bay_label = str(target_bay)
        min_r = self.wheelbase_m / math.tan(math.radians(max(5.0, self.max_steer_deg)))
        if min_r > 0.34:
            return self._build_wide_radius_route(sampled_track, max(0.47, min_r + 0.015))

        roads = {r["id"]: r for r in sampled_track["roads"]}
        outer_pts = roads["outer_loop"]["points"]
        inner_pts = roads["inner_loop_u"]["points"]
        bays = {str(b["label"]): b for b in sampled_track["parking_bays"]}
        bay = bays.get(self.target_bay_label, next(iter(bays.values())))

        route: list[dict[str, Any]] = []

        def add_pt(x: float, y: float, stage: str, v_ref: float, lookahead: float = 0.26) -> None:
            if route:
                prev = route[-1]
                d = math.hypot(x - prev["x"], y - prev["y"])
                if d < 1e-4:
                    return
                s = prev["s"] + d
            else:
                s = 0.0
            route.append(
                {
                    "s": round(s, 5),
                    "x": round(x, 5),
                    "y": round(y, 5),
                    "stage": stage,
                    "v_ref": v_ref,
                    "lookahead": lookahead,
                    "reverse": False,
                }
            )

        def add_interp(
            x0: float, y0: float, x1: float, y1: float, stage: str, v_ref: float, lookahead: float = 0.26
        ) -> None:
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(2, math.ceil(dist / 0.02))
            for k in range(1, steps + 1):
                t = k / steps
                add_pt(x0 + t * (x1 - x0), y0 + t * (y1 - y0), stage, v_ref, lookahead)

        # Stage 0-3: Follow outer_loop from left-straight start_zone (x=0.20, y≈0.84) clockwise
        # past crosswalk pedestrian yield -> top fog slalom -> right mounds -> bottom QR/red straight
        start_idx = next(
            i for i, p in enumerate(outer_pts) if p["x"] < 0.25 and 0.83 <= p["y"] <= 0.90
        )
        n_outer = len(outer_pts) - 1
        fog_obstacles = sampled_track.get("fog_obstacles", [])

        # Travel ~92% around outer_loop until reaching x=0.20, y≈0.54 heading north toward T-junction
        for step in range(n_outer):
            p = outer_pts[(start_idx + step) % n_outer]
            x, y = p["x"], p["y"]
            if step < 60 and x < 0.35 and 0.80 <= y <= 1.85:
                stage = "⓪ 出发区 → 斑马线礼让 (V01 01:26)"
                v_ref = 0.34 if y < 1.32 else 0.44
                la = 0.24
            elif y > 1.95 and x <= 2.30:
                stage = "① 顶直道穿雾绕障 (F14 #012-#072)"
                v_ref = 0.44 if 0.90 <= x <= 2.20 else 0.48
                if 0.90 <= x <= 2.18 and fog_obstacles:
                    dy_sum = 0.0
                    for obs in fog_obstacles:
                        ox = float(obs["x_m"])
                        oy = float(obs["y_m"])
                        gauss = math.exp(-((x - ox) / 0.17) ** 2)
                        if oy > 2.20:
                            dy_sum += -0.082 * gauss
                        else:
                            dy_sum += 0.055 * gauss
                    y = max(2.06, min(2.262, y + dy_sum))
                if 1.00 <= x <= 2.05 and fog_obstacles:
                    v_ref = 0.36
                    la = 0.20
                else:
                    la = 0.22 if v_ref < 0.40 else 0.27
            elif x > 2.65:
                stage = "② 右外直道向南 (F14 #084-#120)"
                v_ref = 0.36 if (y > 1.85 or y < 0.55) else 0.50
                la = 0.22 if v_ref < 0.40 else 0.27
            elif y < 0.42:
                stage = "③ 底直道红牌/方格线/二维码 (F14 #132-#169)"
                v_ref = 0.36 if (x > 2.60 or x < 0.58) else 0.48
                la = 0.22 if v_ref < 0.40 else 0.27
            else:
                stage = "④ 左直道趋近内支路 T 口 (F14 #178-#186)"
                v_ref = 0.42
                la = 0.27
            add_pt(x, y, stage, v_ref, la)
            # Stop on left vertical straight before T-junction at (0.20, 0.65)
            if step > 180 and x < 0.25 and 0.48 <= y <= 0.58:
                break

        # Stage 4-6: Enter inner_loop_u smoothly from T-junction -> bottom inner -> AB vertical -> parking corridor
        # Pick inner_pts starting from x >= 0.38 on bottom inner branch up to bay approach
        inner_start = next(i for i, p in enumerate(inner_pts) if p["x"] >= 0.38 and p["y"] < 0.85)
        cx_bay = float(bay["center_x_m"])
        r_park = 0.295
        x_turn_start = cx_bay + r_park
        y_entry = float(bay["y1_m"]) + 0.23  # 1.57 + 0.23 = 1.80m for clean turn-in clearance

        for p in inner_pts[inner_start:]:
            x, y = p["x"], p["y"]
            if y < 0.90 and x < 1.90:
                stage = "④ 内下支路向东（红牌北侧）(F14 #193-#206)"
                v_ref = 0.44
                la = 0.25
            elif x > 1.90 and y < 1.48:
                stage = "⑤ 内右竖道 A B 旁向北 (F14 #212-#224)"
                v_ref = 0.35 if abs(p["curvature"]) > 0.5 else 0.44
                la = 0.22
            else:
                stage = f"⑥ 车位通道向西寻 {self.target_bay_label} 号位 (F14 #230-#242)"
                v_ref = 0.34 if abs(p["curvature"]) > 0.5 else 0.40
                la = 0.21

            # Blend smoothly toward y_entry as we approach x_turn_start along top parking corridor
            if y > 1.54 and x < 2.02:
                blend = max(0.0, min(1.0, (2.02 - x) / max(0.12, 2.02 - x_turn_start)))
                y_tgt = y + blend * (y_entry - y)
                add_pt(x, y_tgt, stage, v_ref, la)
                if x <= x_turn_start:
                    break
            else:
                add_pt(x, y, stage, v_ref, la)

        # Stage 7: Smooth 90-deg Ackermann left turn (west -x -> south -y) into target bay
        turn_cx = cx_bay + r_park
        turn_cy = y_entry - r_park
        arc_steps = 24
        for k in range(1, arc_steps + 1):
            ang = 0.5 * math.pi + (k / arc_steps) * (0.5 * math.pi)
            ax = turn_cx + r_park * math.cos(ang)
            ay = turn_cy + r_park * math.sin(ang)
            add_pt(ax, ay, f"⑦ 左转入库 {self.target_bay_label} 号车位 (F14 #248-#278)", 0.24, 0.18)

        # Final straight segment into bay center so 0.29m vehicle OBB sits completely inside 0.31m bay
        y_stop = float(bay["y1_m"]) - 0.065  # 1.57 - 0.065 = 1.505 m -> front 1.265 >= 1.26, rear 1.555 <= 1.57
        add_interp(
            cx_bay,
            turn_cy,
            cx_bay,
            y_stop,
            f"⑦ 车位 {self.target_bay_label} 停稳倒计时 (F14 #254-#278)",
            0.18,
            0.15,
        )

        self.waypoints = route
        self._rebuild_segments()
        self.total_length_m = route[-1]["s"] if route else 1.0
        self.reset()
        return route

    def _rebuild_segments(self) -> None:
        segs: list[tuple[int, int, bool]] = []
        if not self.waypoints:
            self._segments = segs
            return
        start = 0
        cur_rev = bool(self.waypoints[0].get("reverse", False))
        for i in range(1, len(self.waypoints)):
            rev = bool(self.waypoints[i].get("reverse", False))
            if rev != cur_rev:
                segs.append((start, i - 1, cur_rev))
                start = i
                cur_rev = rev
        segs.append((start, len(self.waypoints) - 1, cur_rev))
        self._segments = segs

    def _build_wide_radius_route(self, sampled_track: dict[str, Any], r_turn: float) -> list[dict[str, Any]]:
        """Wide-arc + 3-point K-turn demo route for stock Boshi C1 (R_min = 0.4536 m)."""
        bays = {str(b["label"]): b for b in sampled_track["parking_bays"]}
        bay = bays.get(self.target_bay_label, next(iter(bays.values())))
        fog_obstacles = sampled_track.get("fog_obstacles", [])
        cx_bay = float(bay["center_x_m"])

        route: list[dict[str, Any]] = []

        def add_pt(
            x: float, y: float, stage: str, v_ref: float, lookahead: float = 0.28, reverse: bool = False
        ) -> None:
            if route:
                prev = route[-1]
                d = math.hypot(x - prev["x"], y - prev["y"])
                if d < 1e-4 and bool(prev.get("reverse", False)) == reverse:
                    return
                s = prev["s"] + d
            else:
                s = 0.0
            route.append(
                {
                    "s": round(s, 5),
                    "x": round(x, 5),
                    "y": round(y, 5),
                    "stage": stage,
                    "v_ref": v_ref,
                    "lookahead": lookahead,
                    "reverse": reverse,
                }
            )

        def add_line(
            x0: float,
            y0: float,
            x1: float,
            y1: float,
            stage: str,
            v_ref: float,
            lookahead: float = 0.28,
            reverse: bool = False,
            fog_avoid: bool = False,
        ) -> None:
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(2, math.ceil(dist / 0.02))
            for k in range(0 if not route else 1, steps + 1):
                t = k / steps
                px = x0 + t * (x1 - x0)
                py = y0 + t * (y1 - y0)
                if fog_avoid and 0.90 <= px <= 2.18 and fog_obstacles:
                    dy_sum = 0.0
                    for obs in fog_obstacles:
                        ox, oy = float(obs["x_m"]), float(obs["y_m"])
                        gauss = math.exp(-((px - ox) / 0.22) ** 2)
                        dy_sum += (-0.072 if oy > 2.20 else 0.052) * gauss
                    py = max(2.07, min(2.26, py + dy_sum))
                add_pt(px, py, stage, v_ref, lookahead, reverse=reverse)

        def add_arc(
            cx: float,
            cy: float,
            radius: float,
            ang0: float,
            ang1: float,
            stage: str,
            v_ref: float,
            lookahead: float = 0.26,
            reverse: bool = False,
        ) -> tuple[float, float]:
            arc_len = abs(ang1 - ang0) * radius
            steps = max(4, math.ceil(arc_len / 0.02))
            lx, ly = cx + radius * math.cos(ang1), cy + radius * math.sin(ang1)
            for k in range(1, steps + 1):
                a = ang0 + (ang1 - ang0) * (k / steps)
                add_pt(cx + radius * math.cos(a), cy + radius * math.sin(a), stage, v_ref, lookahead, reverse=reverse)
            return lx, ly

        def add_rel_arc(
            x: float,
            y: float,
            yaw: float,
            radius: float,
            d_yaw: float,
            stage: str,
            v_ref: float,
            lookahead: float = 0.22,
            reverse: bool = False,
        ) -> tuple[float, float, float]:
            fwd = not reverse
            sgn_turn = 1.0 if (d_yaw > 0.0) == fwd else -1.0
            cx = x - sgn_turn * radius * math.sin(yaw)
            cy = y + sgn_turn * radius * math.cos(yaw)
            steps = max(4, math.ceil(abs(d_yaw) * radius / 0.015))
            for k in range(1, steps + 1):
                a = yaw + d_yaw * (k / steps)
                px = cx + sgn_turn * radius * math.sin(a)
                py = cy - sgn_turn * radius * math.cos(a)
                add_pt(px, py, stage, v_ref, lookahead, reverse=reverse)
            yaw_end = yaw + d_yaw
            return (
                cx + sgn_turn * radius * math.sin(yaw_end),
                cy - sgn_turn * radius * math.cos(yaw_end),
                yaw_end,
            )

        r = r_turn
        s0 = "⓪ 出发区 → 斑马线礼让 (V01 01:26)"
        s1 = "① 顶直道穿雾绕障 (F14 #012-#072)"
        s2 = "② 右外直道向南 (F14 #084-#120)"
        s3 = "③ 底直道红牌/方格线/二维码 (F14 #132-#169)"
        s4 = "④ 左直道趋近内支路 T 口 (K-turn)"
        s4b = "④ 内下支路向东（红牌北侧）(F14 #193-#206)"
        s5 = "⑤ 内右竖道 A B 旁向北 (F14 #212-#224)"
        s6 = f"⑥ 车位通道向西寻 {self.target_bay_label} 号位 (F14 #230-#242)"
        s7 = f"⑦ 三点转向入库 {self.target_bay_label} 号车位"
        s7b = f"⑦ 车位 {self.target_bay_label} 停稳倒计时"

        # Outer loop clockwise with wide R=r_turn corners
        add_line(0.20, 0.84, 0.20, 2.20 - r, s0, 0.34, 0.24)
        add_arc(0.20 + r, 2.20 - r, r, math.pi, 0.5 * math.pi, s1, 0.34, 0.25)
        add_line(0.20 + r, 2.20, 3.00 - r, 2.20, s1, 0.36, 0.22, fog_avoid=True)
        add_arc(3.00 - r, 2.20 - r, r, 0.5 * math.pi, 0.0, s2, 0.34, 0.25)
        add_line(3.00, 2.20 - r, 3.00, 0.20 + r, s2, 0.44, 0.28)
        add_arc(3.00 - r, 0.20 + r, r, 0.0, -0.5 * math.pi, s3, 0.34, 0.25)
        add_line(3.00 - r, 0.20, 0.19 + r, 0.20, s3, 0.42, 0.28)
        add_arc(0.19 + r, 0.20 + r, r, -0.5 * math.pi, -math.pi, s4, 0.30, 0.24)

        # T-junction 3-point K-turn onto inner lower branch y=0.65 (all clearances > 85 mm)
        add_line(0.19, 0.20 + r, 0.19, 0.35, s4, 0.20, 0.18, reverse=True)
        tx, ty, tyaw = add_rel_arc(0.19, 0.35, 0.5 * math.pi, r, -math.radians(55.0), s4, 0.24, 0.22, reverse=False)
        tx, ty, tyaw = add_rel_arc(tx, ty, tyaw, r, -math.radians(35.0), s4, 0.20, 0.20, reverse=True)
        add_line(tx, ty, 2.22 - r, 0.65, s4b, 0.40, 0.26)

        # Inner U-loop corners (R = r_turn) over mound_2 and onto parking corridor y=1.72
        add_arc(2.22 - r, 0.65 + r, r, -0.5 * math.pi, 0.0, s5, 0.32, 0.24)
        add_line(2.22, 0.65 + r, 2.22, 1.72 - r, s5, 0.36, 0.25)
        add_arc(2.22 - r, 1.72 - r, r, 0.0, 0.5 * math.pi, s6, 0.30, 0.24)
        x_bay_start = cx_bay + 0.35
        if x_bay_start > 2.22 - r + 1e-3:
            add_line(2.22 - r, 1.72, x_bay_start, 1.72, s6, 0.16, 0.16, reverse=True)
        else:
            add_line(2.22 - r, 1.72, x_bay_start, 1.72, s6, 0.34, 0.24)

        # Target parking bay 3-point forward alignment (all clearances > 140 mm)
        bx, by, byaw = add_rel_arc(x_bay_start, 1.72, math.pi, r, math.radians(60.0), s7, 0.20, 0.14, reverse=False)
        bx, by, byaw = add_rel_arc(bx, by, byaw, r, math.radians(30.0), s7, 0.16, 0.14, reverse=True)
        y_stop = float(bay["y1_m"]) - 0.056  # C1 length 0.2827 m centered inside 0.31 m bay
        add_line(bx, by, cx_bay, y_stop, s7b, 0.16, 0.13)

        self.waypoints = route
        self._rebuild_segments()
        self.total_length_m = route[-1]["s"] if route else 1.0
        self.reset()
        return route

    def evaluate(self, x: float, y: float, yaw: float, dt: float) -> tuple[ControlCommand, str, float, bool]:
        """Compute segmented Pure Pursuit command (forward & reverse), stage, progress, parked flag."""
        if not self.waypoints or not self._segments:
            return ControlCommand(target_v_mps=0.0, target_steer_rad=0.0), "未初始化路线", 0.0, False

        n = len(self.waypoints)
        seg_start, seg_end, is_rev = self._segments[self._seg_idx]
        search_end = min(seg_end + 1, self._wp_cursor + 35)
        best_i = max(seg_start, min(self._wp_cursor, seg_end))
        best_d2 = float("inf")
        for i in range(best_i, search_end):
            dx = x - self.waypoints[i]["x"]
            dy = y - self.waypoints[i]["y"]
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_i = i
        self._wp_cursor = best_i

        # Advance cleanly across forward/reverse segment cusps without skipping waypoints
        if self._seg_idx < len(self._segments) - 1:
            seg_goal = self.waypoints[seg_end]
            d_seg = math.hypot(seg_goal["x"] - x, seg_goal["y"] - y)
            passed_plane = False
            if best_i >= seg_end - 1 and seg_end > seg_start:
                prev_wp = self.waypoints[seg_end - 1]
                tx = seg_goal["x"] - prev_wp["x"]
                ty = seg_goal["y"] - prev_wp["y"]
                if tx * (seg_goal["x"] - x) + ty * (seg_goal["y"] - y) <= 0.0:
                    passed_plane = True
            if (best_i >= seg_end - 2 and d_seg < 0.045) or passed_plane:
                self._seg_idx += 1
                seg_start, seg_end, is_rev = self._segments[self._seg_idx]
                self._wp_cursor = seg_start
                best_i = seg_start

        cur_wp = self.waypoints[best_i]
        seg_goal = self.waypoints[seg_end]
        end_wp = self.waypoints[-1]
        dist_to_seg_end = math.hypot(seg_goal["x"] - x, seg_goal["y"] - y)
        dist_to_goal = math.hypot(end_wp["x"] - x, end_wp["y"] - y)
        pct = min(100.0, round(100.0 * cur_wp["s"] / max(1e-6, self.total_length_m), 1))

        if self._seg_idx == len(self._segments) - 1 and best_i >= n - 6 and dist_to_goal < 0.035:
            self._parked = True
        if self._parked:
            return ControlCommand(target_v_mps=0.0, target_steer_rad=0.0), cur_wp["stage"], 100.0, True

        la = float(cur_wp["lookahead"])
        target_wp = seg_goal
        s0 = cur_wp["s"]
        for i in range(best_i, seg_end + 1):
            if self.waypoints[i]["s"] - s0 >= la:
                target_wp = self.waypoints[i]
                break

        dx = target_wp["x"] - x
        dy = target_wp["y"] - y
        c, s = math.cos(yaw), math.sin(yaw)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c
        ld = max(0.08, math.hypot(lx, ly))
        curvature = 2.0 * ly / (ld * ld)
        steer = math.atan(self.wheelbase_m * curvature)

        v_mag = float(cur_wp["v_ref"])
        if self._seg_idx < len(self._segments) - 1 and best_i >= seg_end - 8:
            v_mag = min(v_mag, max(0.10, dist_to_seg_end * 1.4))
        elif self._seg_idx == len(self._segments) - 1 and best_i >= n - 18:
            v_mag = min(v_mag, max(0.10, dist_to_goal * 1.1))

        v_cmd = -v_mag if is_rev else v_mag
        return ControlCommand(target_v_mps=v_cmd, target_steer_rad=steer), cur_wp["stage"], pct, False

    def step(self, dt: float) -> ControlCommand:
        return ControlCommand(target_v_mps=0.0, target_steer_rad=0.0)
