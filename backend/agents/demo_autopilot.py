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

    def __init__(self, wheelbase_m: float = 0.19) -> None:
        self.wheelbase_m = wheelbase_m
        self.target_bay_label = "4"
        self.waypoints: list[dict[str, Any]] = []
        self.total_length_m = 1.0
        self.reset()

    def reset(self) -> None:
        self._wp_cursor = 0
        self._parked = False

    def build_route(self, sampled_track: dict[str, Any], target_bay: str = "4") -> list[dict[str, Any]]:
        """Dynamically build the 7-stage F14/V02 route from sampled track geometry."""
        self.target_bay_label = str(target_bay)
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
        self.total_length_m = route[-1]["s"] if route else 1.0
        self.reset()
        return route

    def evaluate(self, x: float, y: float, yaw: float, dt: float) -> tuple[ControlCommand, str, float, bool]:
        """Compute Pure Pursuit command, stage label, progress pct, and parked flag."""
        if not self.waypoints:
            return ControlCommand(target_v_mps=0.0, target_steer_rad=0.0), "未初始化路线", 0.0, False

        n = len(self.waypoints)
        search_end = min(n, self._wp_cursor + 35)
        best_i = self._wp_cursor
        best_d2 = float("inf")
        for i in range(self._wp_cursor, search_end):
            dx = x - self.waypoints[i]["x"]
            dy = y - self.waypoints[i]["y"]
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_i = i
        self._wp_cursor = best_i

        cur_wp = self.waypoints[best_i]
        end_wp = self.waypoints[-1]
        dist_to_goal = math.hypot(end_wp["x"] - x, end_wp["y"] - y)
        pct = min(100.0, round(100.0 * cur_wp["s"] / max(1e-6, self.total_length_m), 1))

        if best_i >= n - 6 and dist_to_goal < 0.035:
            self._parked = True
        if self._parked:
            return ControlCommand(target_v_mps=0.0, target_steer_rad=0.0), cur_wp["stage"], 100.0, True

        la = float(cur_wp["lookahead"])
        target_wp = end_wp
        s0 = cur_wp["s"]
        for i in range(best_i, n):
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

        # Gentle slowdown as approaching exact bay stop point
        v_cmd = float(cur_wp["v_ref"])
        if best_i >= n - 18:
            v_cmd = min(v_cmd, max(0.10, dist_to_goal * 1.1))

        return ControlCommand(target_v_mps=v_cmd, target_steer_rad=steer), cur_wp["stage"], pct, False

    def step(self, dt: float) -> ControlCommand:
        return ControlCommand(target_v_mps=0.0, target_steer_rad=0.0)
