"""50 Hz simulation engine supporting video-aligned DemoAutopilotAgent & ManualKeyboardAgent."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Literal

from backend.agents import DemoAutopilotAgent, ManualKeyboardAgent, create_agent
from backend.core.vehicle import AckermannVehicle, VehicleParams
from backend.schema.coords import arena2d_to_yup3d
from backend.schema.models import ManualInput, VehicleStateFrame
from backend.track import load_and_build_track


class SimulationEngine:
    """Drives AckermannVehicle over track_v1 with fog visibility and parking dwell HUD."""

    DWELL_TARGET_S = 2.0

    def __init__(
        self,
        track_path: Path,
        dt_s: float = 0.02,
        agent_id: str = "demo_autopilot",
        target_bay: str = "4",
    ) -> None:
        self.track_path = track_path
        self.dt_s = dt_s
        self.track, self.validation = load_and_build_track(track_path)
        self.arena_w = float(self.track["arena"]["inner_width_m"])
        self.arena_h = float(self.track["arena"]["inner_height_m"])

        self.agent_id = agent_id
        self.target_bay = str(target_bay)
        self.fog_enabled = True
        self.running = False

        self.demo_agent = DemoAutopilotAgent()
        self.manual_agent = ManualKeyboardAgent()
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)

        self.spawn_map: dict[str, dict[str, Any]] = {
            sp["id"]: sp for sp in self.track.get("spawn_points", [])
        }
        self.vehicle = AckermannVehicle(x=0.24, y=1.80, yaw=0.5 * math.pi, params=VehicleParams())
        self.reset()

    def reload_track(self) -> None:
        self.track, self.validation = load_and_build_track(self.track_path)
        self.arena_w = float(self.track["arena"]["inner_width_m"])
        self.arena_h = float(self.track["arena"]["inner_height_m"])
        self.spawn_map = {sp["id"]: sp for sp in self.track.get("spawn_points", [])}
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)

    def select_agent(self, agent_id: str) -> VehicleStateFrame:
        create_agent(agent_id)  # validate existence in registry
        self.agent_id = agent_id
        self.running = False
        return self.reset()

    def set_target_bay(self, bay_label: str) -> VehicleStateFrame:
        valid_labels = {str(b["label"]) for b in self.track["parking_bays"]}
        if str(bay_label) not in valid_labels:
            raise KeyError(f"Unknown parking bay: {bay_label}")
        self.target_bay = str(bay_label)
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)
        self.running = False
        return self.reset()

    def set_fog_enabled(self, enabled: bool) -> VehicleStateFrame:
        self.fog_enabled = bool(enabled)
        self.last_frame = self._build_frame()
        return self.last_frame

    def reset(self, spawn_id: str | None = None) -> VehicleStateFrame:
        self.step_count = 0
        self.time_s = 0.0
        self.dwell_elapsed_s = 0.0
        self.dwell_status: Literal["none", "counting", "completed"] = "none"
        self.demo_stage = "准备就绪"
        self.demo_progress_pct = 0.0
        self.demo_agent.reset()
        self.manual_agent.reset()

        if spawn_id and spawn_id in self.spawn_map:
            self.active_spawn_id = spawn_id
            sp = self.spawn_map[spawn_id]
            x0, y0, yaw0 = float(sp["x_m"]), float(sp["y_m"]), float(sp["yaw_rad"])
            init_v = 0.0
        elif self.agent_id == "demo_autopilot" and len(self.demo_route) >= 2:
            self.active_spawn_id = "demo_start"
            p0, p1 = self.demo_route[0], self.demo_route[1]
            x0, y0 = float(p0["x"]), float(p0["y"])
            yaw0 = math.atan2(p1["y"] - y0, p1["x"] - x0)
            init_v = 0.35
            self.demo_stage = p0["stage"]
        else:
            default_sp = self.track["spawn_points"][0]
            self.active_spawn_id = default_sp["id"]
            x0, y0, yaw0 = float(default_sp["x_m"]), float(default_sp["y_m"]), float(default_sp["yaw_rad"])
            init_v = 0.0

        self.vehicle = AckermannVehicle(x=x0, y=y0, yaw=yaw0, v=init_v, steer=0.0, params=VehicleParams())
        self.last_frame = self._build_frame()
        return self.last_frame

    def teleport(self, spawn_id: str) -> VehicleStateFrame:
        if spawn_id not in self.spawn_map:
            raise KeyError(f"Unknown spawn_id: {spawn_id}")
        return self.reset(spawn_id)

    def set_manual_input(self, manual: ManualInput) -> None:
        self.manual_agent.set_input(manual)

    def _compute_fog_alpha(self, x: float, y: float) -> float:
        if not self.fog_enabled:
            return 0.0
        fog_zone = next(
            (z for z in self.track.get("zone_hints", []) if z["id"] == "zone_1_fog"),
            None,
        )
        if not fog_zone:
            return 0.0
        x0, y0, x1, y1 = fog_zone["rect_m"]
        if not (x0 - 0.12 <= x <= x1 + 0.12 and y0 <= y <= y1):
            return 0.0
        ramp = 0.24
        tx = min((x - (x0 - 0.05)) / ramp, ((x1 + 0.05) - x) / ramp, 1.0)
        ty = min((y - y0) / 0.08, (y1 - y) / 0.08, 1.0)
        t = max(0.0, min(1.0, min(tx, ty)))
        smooth = t * t * (3.0 - 2.0 * t)
        return round(0.95 * smooth, 4)

    def _classify_location(self, x: float, y: float) -> tuple[str, str]:
        for bay in self.track["parking_bays"]:
            if bay["x0_m"] <= x <= bay["x1_m"] and bay["y0_m"] <= y <= bay["y1_m"]:
                return bay["id"], f"停车位 {bay['label']}"
        for sb in self.track.get("side_bays", []):
            if sb["x0_m"] <= x <= sb["x1_m"] and sb["y0_m"] <= y <= sb["y1_m"]:
                return sb["id"], f"侧停位 {sb['label']}"

        best_road = "off_road"
        best_dist = float("inf")
        for road in self.track["roads"]:
            hw = float(road["width_m"]) * 0.5
            for p in road["points"]:
                d = math.hypot(x - p["x"], y - p["y"])
                if d <= hw and d < best_dist:
                    best_dist = d
                    best_road = road["id"]

        for zh in self.track.get("zone_hints", []):
            x0, y0, x1, y1 = zh["rect_m"]
            if x0 <= x <= x1 and y0 <= y <= y1:
                return best_road, zh["label"]

        if best_road != "off_road":
            label = next((r["label"] for r in self.track["roads"] if r["id"] == best_road), best_road)
            return best_road, label
        return "off_road", "蓝底场外/非道路区域"

    def _update_dwell(self, road_id: str, parked_flag: bool) -> None:
        in_parking_bay = road_id.startswith("bay_")
        if in_parking_bay and (parked_flag or abs(self.vehicle.v) < 0.04):
            if self.dwell_status != "completed":
                self.dwell_elapsed_s += self.dt_s
                if self.dwell_elapsed_s >= self.DWELL_TARGET_S:
                    self.dwell_status = "completed"
                else:
                    self.dwell_status = "counting"
        elif not in_parking_bay:
            self.dwell_elapsed_s = 0.0
            self.dwell_status = "none"

    def _check_obstacles_and_bumps(self) -> tuple[bool, float, bool, float, float, float]:
        min_clearance = 9.99
        for obs in self.track.get("fog_obstacles", []):
            clr = self.vehicle.clearance_to_circle(
                float(obs["x_m"]), float(obs["y_m"]), float(obs["radius_m"])
            )
            if clr < min_clearance:
                min_clearance = clr
        obstacle_hit = min_clearance < 0.0

        on_bumpy = False
        for bz in self.track.get("bumpy_zones", []):
            dx = self.vehicle.x - float(bz["x_m"])
            dy = self.vehicle.y - float(bz["y_m"])
            ang = float(bz.get("yaw_rad", 0.0))
            c, s = math.cos(-ang), math.sin(-ang)
            lx = dx * c - dy * s
            ly = dx * s + dy * c
            if abs(lx) <= 0.5 * float(bz["length_m"]) and abs(ly) <= 0.5 * float(bz["width_m"]):
                on_bumpy = True
                break

        bump_pitch_deg = 0.0
        bump_roll_deg = 0.0
        bump_heave_m = 0.0
        if on_bumpy and abs(self.vehicle.v) > 0.03:
            phase = self.time_s * 18.0 + self.vehicle.x * 48.0 + self.vehicle.y * 48.0
            amp = min(1.0, abs(self.vehicle.v) / 0.35)
            bump_pitch_deg = round(1.8 * math.sin(phase) * amp, 3)
            bump_roll_deg = round(1.2 * math.cos(phase * 0.79) * amp, 3)
            bump_heave_m = round(0.004 * math.sin(phase * 1.25) * amp, 5)

        return obstacle_hit, round(min_clearance, 4), on_bumpy, bump_pitch_deg, bump_roll_deg, bump_heave_m

    def _build_frame(self) -> VehicleStateFrame:
        x3d, y3d, z3d = arena2d_to_yup3d(self.vehicle.x, self.vehicle.y, 0.0, self.arena_h)
        road_id, zone = self._classify_location(self.vehicle.x, self.vehicle.y)
        fog_alpha = self._compute_fog_alpha(self.vehicle.x, self.vehicle.y)
        (
            obstacle_hit,
            min_clearance,
            on_bumpy,
            bump_pitch_deg,
            bump_roll_deg,
            bump_heave_m,
        ) = self._check_obstacles_and_bumps()
        remaining = max(0.0, round(self.DWELL_TARGET_S - self.dwell_elapsed_s, 2))
        if self.dwell_status == "completed":
            remaining = 0.0

        return VehicleStateFrame(
            step=self.step_count,
            running=self.running,
            time_s=round(self.time_s, 4),
            agent_id=self.agent_id,
            target_bay=self.target_bay,
            spawn_id=self.active_spawn_id,
            x_m=round(self.vehicle.x, 4),
            y_m=round(self.vehicle.y, 4),
            yaw_rad=round(self.vehicle.yaw, 4),
            x_3d=round(x3d, 4),
            y_3d=round(y3d, 4),
            z_3d=round(z3d, 4),
            v_mps=round(self.vehicle.v, 4),
            steer_deg=round(math.degrees(self.vehicle.steer), 2),
            obb_2d=[(round(px, 4), round(py, 4)) for px, py in self.vehicle.obb_corners()],
            in_bounds=self.vehicle.within_bounds(self.arena_w, self.arena_h),
            current_zone=zone,
            active_road_id=road_id,
            demo_stage=self.demo_stage,
            demo_progress_pct=self.demo_progress_pct,
            dwell_status=self.dwell_status,
            dwell_remaining_s=remaining,
            fog_alpha=fog_alpha,
            fog_enabled=self.fog_enabled,
            obstacle_hit=obstacle_hit,
            min_obstacle_clearance_m=min_clearance,
            on_bumpy_road=on_bumpy,
            bump_pitch_deg=bump_pitch_deg,
            bump_roll_deg=bump_roll_deg,
            bump_heave_m=bump_heave_m,
        )

    def step(self) -> VehicleStateFrame:
        parked_flag = False
        if self.agent_id == "demo_autopilot":
            cmd, stage, pct, parked_flag = self.demo_agent.evaluate(
                self.vehicle.x, self.vehicle.y, self.vehicle.yaw, self.dt_s
            )
            self.demo_stage = stage
            self.demo_progress_pct = pct
        else:
            cmd = self.manual_agent.step(self.dt_s)
            self.demo_stage = "手动试驾"

        _, _, on_bumpy, _, _, _ = self._check_obstacles_and_bumps()
        target_v = cmd.target_v_mps * (0.88 if on_bumpy else 1.0)
        self.vehicle.step(target_v, cmd.target_steer_rad, self.dt_s)
        self.step_count += 1
        self.time_s = round(self.step_count * self.dt_s, 4)

        road_id, _ = self._classify_location(self.vehicle.x, self.vehicle.y)
        self._update_dwell(road_id, parked_flag)
        if self.dwell_status == "completed" and self.agent_id == "demo_autopilot":
            self.running = False

        self.last_frame = self._build_frame()
        return self.last_frame
