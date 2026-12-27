"""50 Hz simulation engine supporting video-aligned DemoAutopilotAgent & ManualKeyboardAgent."""

from __future__ import annotations

import math
import os
import random
import secrets
from dataclasses import asdict
from pathlib import Path
from typing import Any, Literal

from backend.agents import DemoAutopilotAgent, ExternalHilAgent, ManualKeyboardAgent, create_agent
from backend.bridge.hil_bridge import (
    SENSOR_FLAG_FOG_ACTIVE,
    SENSOR_FLAG_OBSTACLE_HIT,
    SENSOR_FLAG_ON_BUMPY,
    SENSOR_FLAG_ON_MOUND,
    SENSOR_FLAG_PED_HIT,
)
from backend.core.vehicle import AckermannVehicle, VehicleParams
from backend.referee import RefereeEngine
from backend.schema.coords import arena2d_to_yup3d
from backend.schema.models import FogObstacleState, ManualInput, VehicleStateFrame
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

        self.vehicle_params = VehicleParams()
        self.demo_agent = DemoAutopilotAgent(
            wheelbase_m=self.vehicle_params.wheelbase_m,
            max_steer_deg=self.vehicle_params.max_steer_deg,
        )
        self.manual_agent = ManualKeyboardAgent(
            max_speed_mps=1.40, max_steer_deg=self.vehicle_params.max_steer_deg
        )
        self.hil_agent = ExternalHilAgent(max_steer_deg=self.vehicle_params.max_steer_deg)
        self.algo_v1_status = "视觉v1 · 就绪"
        self.last_yaw_rate_rad_s = 0.0
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)

        self.spawn_map: dict[str, dict[str, Any]] = {
            sp["id"]: sp for sp in self.track.get("spawn_points", [])
        }
        self.vehicle = AckermannVehicle(
            x=0.24, y=1.80, yaw=0.5 * math.pi, params=self.vehicle_params
        )
        self._base_bay_labels = [str(b["label"]) for b in self.track.get("parking_bays", [])]
        self.bay_numbers = list(self._base_bay_labels)
        self.bay_seed = 0
        self.fog_seed = 0
        self.fog_obs_static_override: bool | None = None
        self.fog_seed_override: int | None = None
        self.bay_seed_override: int | None = None
        self.fog_obstacle_bounds: list[dict[str, float]] = []
        self.fog_obstacles_live: list[dict[str, Any]] = []
        self._task_provider: Any = None
        self.auto_pause_on_violation: bool = False
        self.last_auto_pause_reason: str | None = None
        self.referee = RefereeEngine(self.track, self.vehicle_params)
        self.reset()

    def set_task_provider(self, provider: Any) -> None:
        """Register callback returning TaskService.current() for authoritative referee checks."""
        self._task_provider = provider

    def sync_referee_task(self, task_current: dict[str, Any] | None) -> None:
        """Refresh referee task mirror immediately after TaskService ticks on the latest frame."""
        self.referee.sync_task_state(task_current, self.last_frame)
        self.last_frame = self.last_frame.model_copy(
            update={
                "referee_verdict": self.referee.verdict,
                "referee_violations": self.referee.violation_count,
                "referee_warnings": self.referee.warning_count,
            }
        )

    def get_physics_config(self) -> dict[str, Any]:
        """Return active 4-wheel Ackermann + dual rear BLDC params and derived specs."""
        return {
            "params": asdict(self.vehicle_params),
            "derived": self.vehicle_params.derived_specs(),
            "telemetry": {
                "vx_mps": round(self.vehicle.vx, 4),
                "vy_mps": round(self.vehicle.vy, 4),
                "slip_angle_deg": round(self.vehicle.slip_angle_deg, 2),
                "ax_mps2": round(self.vehicle.ax, 3),
                "ay_mps2": round(self.vehicle.ay, 3),
                "steer_fl_deg": round(math.degrees(self.vehicle.steer_fl), 2),
                "steer_fr_deg": round(math.degrees(self.vehicle.steer_fr), 2),
                "wheel_fz_n": [round(x, 3) for x in self.vehicle.wheel_fz_n],
                "surface_mu": round(self.vehicle.surface_mu, 3),
                "friction_usage_pct": self.vehicle.friction_usage_pct,
                "traction_limited": self.vehicle.traction_limited,
            },
        }

    def update_physics_params(self, updates: dict[str, Any]) -> dict[str, Any]:
        """Update whitelisted VehicleParams fields at runtime and sync agents."""
        valid_fields = set(asdict(self.vehicle_params).keys())
        for key, value in updates.items():
            if value is not None and key in valid_fields:
                if key == "diff_mode" and value not in ("ackermann_ediff", "locked", "open"):
                    continue
                setattr(self.vehicle_params, key, value)
        self.vehicle.params = self.vehicle_params
        self.referee.vehicle_params = self.vehicle_params
        self.demo_agent.wheelbase_m = self.vehicle_params.wheelbase_m
        self.demo_agent.max_steer_deg = self.vehicle_params.max_steer_deg
        self.manual_agent.max_steer_rad = math.radians(self.vehicle_params.max_steer_deg)
        self.hil_agent.max_steer_rad = math.radians(self.vehicle_params.max_steer_deg)
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)
        self.last_frame = self._build_frame()
        return self.get_physics_config()

    def reset_physics_params(self) -> dict[str, Any]:
        """Restore VehicleParams to defaults and synchronize vehicle/agents."""
        self.vehicle_params = VehicleParams()
        self.vehicle.params = self.vehicle_params
        self.referee.vehicle_params = self.vehicle_params
        self.demo_agent.wheelbase_m = self.vehicle_params.wheelbase_m
        self.demo_agent.max_steer_deg = self.vehicle_params.max_steer_deg
        self.manual_agent.max_steer_rad = math.radians(self.vehicle_params.max_steer_deg)
        self.hil_agent.max_steer_rad = math.radians(self.vehicle_params.max_steer_deg)
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)
        self.last_frame = self._build_frame()
        return self.get_physics_config()

    def get_scenario_config(self) -> dict[str, Any]:
        static_flag = (
            self.fog_obs_static_override
            if self.fog_obs_static_override is not None
            else (os.environ.get("FOG_OBS_STATIC", "0") == "1")
        )
        return {
            "fog_seed": self.fog_seed,
            "bay_seed": self.bay_seed,
            "fog_seed_lock": self.fog_seed_override,
            "bay_seed_lock": self.bay_seed_override,
            "fog_obs_static": static_flag,
        }

    def update_scenario_config(
        self,
        *,
        fog_seed_lock: int | None = None,
        update_fog_seed_lock: bool = False,
        bay_seed_lock: int | None = None,
        update_bay_seed_lock: bool = False,
        fog_obs_static: bool | None = None,
    ) -> dict[str, Any]:
        if update_fog_seed_lock:
            self.fog_seed_override = int(fog_seed_lock) if fog_seed_lock is not None else None
        if update_bay_seed_lock:
            self.bay_seed_override = int(bay_seed_lock) if bay_seed_lock is not None else None
        if fog_obs_static is not None:
            self.fog_obs_static_override = bool(fog_obs_static)
        return self.get_scenario_config()

    def reload_track(self) -> None:
        self.track, self.validation = load_and_build_track(self.track_path)
        self.arena_w = float(self.track["arena"]["inner_width_m"])
        self.arena_h = float(self.track["arena"]["inner_height_m"])
        self.spawn_map = {sp["id"]: sp for sp in self.track.get("spawn_points", [])}
        self.demo_route = self.demo_agent.build_route(self.track, self.target_bay)
        self.referee.refresh_track(self.track)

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
        self.hil_agent.reset()
        self.last_yaw_rate_rad_s = 0.0

        peds = self.track.get("pedestrians", [])
        if peds:
            p0 = peds[0]
            self.ped_x = float(p0["start_x_m"])
            self.ped_y = float(p0["y_m"])
            self.ped_end_x = float(p0["end_x_m"])
            self.ped_speed = float(p0["speed_mps"])
            self.ped_radius = float(p0["radius_m"])
            self.ped_trigger_x_max = float(p0["trigger_x_max_m"])
            self.ped_trigger_y_range = tuple(float(v) for v in p0["trigger_y_range_m"])
        else:
            self.ped_x = 0.39
            self.ped_y = 1.28
            self.ped_end_x = 0.035
            self.ped_speed = 0.22
            self.ped_radius = 0.032
            self.ped_trigger_x_max = 0.38
            self.ped_trigger_y_range = (0.74, 1.16)
        self.ped_state: Literal["waiting", "crossing", "crossed"] = "waiting"
        self.ped_yielded = False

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

        self.vehicle = AckermannVehicle(
            x=x0, y=y0, yaw=yaw0, v=init_v, steer=0.0, params=self.vehicle_params
        )
        self._init_bay_labels()
        self._init_fog_obstacles()
        self.last_auto_pause_reason = None
        task_info = self._task_provider() if self._task_provider is not None else None
        self.referee.refresh_track(self.track)
        self.referee.reset(self.active_spawn_id, self.agent_id, self.target_bay, self.vehicle_params, task_info=task_info)
        self.last_frame = self._build_frame()
        return self.last_frame

    def teleport(self, spawn_id: str) -> VehicleStateFrame:
        if spawn_id not in self.spawn_map:
            raise KeyError(f"Unknown spawn_id: {spawn_id}")
        return self.reset(spawn_id)

    def set_manual_input(self, manual: ManualInput) -> None:
        self.manual_agent.set_input(manual)

    def set_hil_command(self, target_v_mps: float, target_steer_rad: float, ctrl_flags: int = 0) -> None:
        self.hil_agent.set_command(target_v_mps, target_steer_rad, ctrl_flags)

    def build_hil_sensor_dict(self) -> dict[str, Any]:
        """Build physical sensor packet for RTOS+C ctrl node (strictly zero ground-truth pose)."""
        f = self.last_frame
        flags = 0
        if f.fog_enabled and f.fog_alpha > 0.05:
            flags |= SENSOR_FLAG_FOG_ACTIVE
        if f.on_bumpy_road:
            flags |= SENSOR_FLAG_ON_BUMPY
        if f.on_low_mound:
            flags |= SENSOR_FLAG_ON_MOUND
        if f.obstacle_hit:
            flags |= SENSOR_FLAG_OBSTACLE_HIT
        if f.pedestrian_hit:
            flags |= SENSOR_FLAG_PED_HIT
        accel_z_g = 1.0 + f.bump_heave_m * 18.0
        return {
            "flags": flags,
            "sim_time_ms": int(round(f.time_s * 1000.0)),
            "wheel_speed_mps": round(self.vehicle.wheel_speed_mps, 4),
            "steer_angle_rad": math.radians(f.steer_deg),
            "imu_yaw_rate_rad_s": round(self.vehicle.yaw_rate, 4),
            "imu_pitch_deg": f.bump_pitch_deg,
            "imu_roll_deg": f.bump_roll_deg,
            "imu_accel_z_g": round(accel_z_g, 4),
            "tof_ranges_m": f.tof_ranges_m,
        }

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
        elif self.dwell_status != "completed":
            self.dwell_elapsed_s = 0.0
            self.dwell_status = "none"

    def _init_bay_labels(self) -> None:
        """Vision v2: shuffle the numbers printed on the four physical parking bays each round."""
        bays = self.track.get("parking_bays", [])
        if self.agent_id in ("algo_v2_vision", "algo_v3_vision"):
            if self.bay_seed_override is not None:
                self.bay_seed = int(self.bay_seed_override)
            else:
                env_seed = os.environ.get("FOG_BAY_SEED", "").strip()
                self.bay_seed = int(env_seed) if env_seed.isdigit() else secrets.randbits(31)
            rng = random.Random(self.bay_seed)
            labels = list(self._base_bay_labels)
            rng.shuffle(labels)
        else:
            self.bay_seed = 0
            labels = list(self._base_bay_labels)
        for bay, label in zip(bays, labels):
            bay["label"] = label
        self.bay_numbers = labels

    def _init_fog_obstacles(self) -> None:
        """Each reset gives the fog cylinders a new seeded walk inside the fog straight.

        The demo autopilot keeps the static reference positions (its offline route is tuned
        for them); vision/manual/external agents get randomized, continuously moving cylinders.
        Set FOG_OBS_STATIC=1 (or scenario API override) to freeze them for every agent.
        """
        defs = self.track.get("fog_obstacles", [])
        static_flag = (
            self.fog_obs_static_override
            if self.fog_obs_static_override is not None
            else (os.environ.get("FOG_OBS_STATIC", "0") == "1")
        )
        moving = self.agent_id != "demo_autopilot" and not static_flag
        if self.fog_seed_override is not None:
            self.fog_seed = int(self.fog_seed_override)
        else:
            env_seed = os.environ.get("FOG_OBS_SEED", "").strip()
            self.fog_seed = int(env_seed) if env_seed.isdigit() else secrets.randbits(31)
        rng = random.Random(self.fog_seed)
        self.fog_obstacles_live = []
        self.fog_obstacle_bounds = []
        for obs in defs:
            bx, by = float(obs["x_m"]), float(obs["y_m"])
            ax, ay = 0.085, 0.035
            x0, x1 = max(0.98, bx - ax), min(2.12, bx + ax)
            y0, y1 = max(2.06, by - ay), min(2.35, by + ay)
            if moving:
                x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
                ang = rng.uniform(0.0, 2.0 * math.pi)
                speed = rng.uniform(0.035, 0.075)
                vx, vy = speed * math.cos(ang), speed * math.sin(ang)
            else:
                x, y, vx, vy = bx, by, 0.0, 0.0
            self.fog_obstacles_live.append(
                {
                    "id": str(obs.get("id", "fog_obs")),
                    "label": str(obs.get("label", "")),
                    "x_m": x,
                    "y_m": y,
                    "vx_mps": vx,
                    "vy_mps": vy,
                    "radius_m": float(obs["radius_m"]),
                    "height_m": float(obs["height_m"]),
                }
            )
            self.fog_obstacle_bounds.append({"x0": x0, "x1": x1, "y0": y0, "y1": y1})

    def _update_fog_obstacles(self) -> None:
        dt = self.dt_s
        for obs, b in zip(self.fog_obstacles_live, self.fog_obstacle_bounds):
            x, y = obs["x_m"] + obs["vx_mps"] * dt, obs["y_m"] + obs["vy_mps"] * dt
            lo_x, hi_x = b["x0"] + obs["radius_m"], b["x1"] - obs["radius_m"]
            lo_y, hi_y = b["y0"] + obs["radius_m"], b["y1"] - obs["radius_m"]
            if lo_x >= hi_x:
                lo_x = hi_x = 0.5 * (b["x0"] + b["x1"])
            if lo_y >= hi_y:
                lo_y = hi_y = 0.5 * (b["y0"] + b["y1"])
            if x < lo_x:
                x, obs["vx_mps"] = lo_x, abs(obs["vx_mps"])
            elif x > hi_x:
                x, obs["vx_mps"] = hi_x, -abs(obs["vx_mps"])
            if y < lo_y:
                y, obs["vy_mps"] = lo_y, abs(obs["vy_mps"])
            elif y > hi_y:
                y, obs["vy_mps"] = hi_y, -abs(obs["vy_mps"])
            obs["x_m"], obs["y_m"] = x, y

    def _check_obstacles_and_bumps(self) -> tuple[bool, float, bool, float, float, float]:
        min_clearance = 9.99
        for obs in self.fog_obstacles_live:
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

    def _compute_mound_perturbation(self) -> tuple[bool, float, float]:
        """Smooth dome heave and pitch when traversing rule low_mounds (not collidable)."""
        on_mound = False
        heave = 0.0
        pitch_deg = 0.0
        fx, fy = math.cos(self.vehicle.yaw), math.sin(self.vehicle.yaw)
        for md in self.track.get("low_mounds", []):
            mx, my = float(md["x_m"]), float(md["y_m"])
            r, h = float(md["radius_m"]), float(md["height_m"])
            dx, dy = self.vehicle.x - mx, self.vehicle.y - my
            d = math.hypot(dx, dy)
            if d < r:
                on_mound = True
                t = d / r
                heave = max(heave, h * math.cos(t * 0.5 * math.pi))
                # Positive pitch when climbing toward mound center, negative when descending
                dot = -(dx * fx + dy * fy) / max(1e-6, r)
                pitch_deg += 4.2 * dot * math.sin(t * math.pi)
        return on_mound, round(heave, 5), round(pitch_deg, 3)

    def _compute_tof_scan(
        self,
        num_beams: int = 15,
        fov_deg: float = 56.0,
        max_range_m: float = 1.20,
    ) -> tuple[float, list[float]]:
        """Exact ray-circle ToF range scan from front bumper (unaffected by fog)."""
        c, s = math.cos(self.vehicle.yaw), math.sin(self.vehicle.yaw)
        ox = self.vehicle.x + (self.vehicle.params.wheelbase_m + self.vehicle.params.front_overhang_m) * c
        oy = self.vehicle.y + (self.vehicle.params.wheelbase_m + self.vehicle.params.front_overhang_m) * s

        targets: list[tuple[float, float, float]] = [
            (float(obs["x_m"]), float(obs["y_m"]), float(obs["radius_m"]))
            for obs in self.fog_obstacles_live
        ]
        if self.track.get("pedestrians"):
            targets.append((self.ped_x, self.ped_y, self.ped_radius))

        half_fov = math.radians(fov_deg * 0.5)
        ranges: list[float] = []
        min_r = max_range_m
        for i in range(num_beams):
            frac = i / max(1, num_beams - 1)
            ang = self.vehicle.yaw - half_fov + frac * (2.0 * half_fov)
            dx, dy = math.cos(ang), math.sin(ang)
            best_t = max_range_m
            for cx, cy, r in targets:
                fx, fy = cx - ox, cy - oy
                proj = fx * dx + fy * dy
                if proj < 0.0:
                    continue
                perp2 = fx * fx + fy * fy - proj * proj
                if perp2 <= r * r:
                    t = proj - math.sqrt(max(0.0, r * r - perp2))
                    if 0.0 <= t < best_t:
                        best_t = t
            best_t = round(best_t, 3)
            ranges.append(best_t)
            if best_t < min_r:
                min_r = best_t
        return round(min_r, 3), ranges

    def _update_pedestrian(self) -> None:
        if not self.track.get("pedestrians"):
            return
        if self.ped_state == "waiting":
            if (
                self.vehicle.x <= self.ped_trigger_x_max
                and self.ped_trigger_y_range[0] <= self.vehicle.y <= self.ped_trigger_y_range[1]
                and math.sin(self.vehicle.yaw) > 0.2
            ):
                self.ped_state = "crossing"
        if self.ped_state == "crossing":
            step_d = self.ped_speed * self.dt_s
            if self.ped_x > self.ped_end_x:
                self.ped_x = max(self.ped_end_x, self.ped_x - step_d)
            else:
                self.ped_x = min(self.ped_end_x, self.ped_x + step_d)
            if abs(self.ped_x - self.ped_end_x) < 1e-4:
                self.ped_state = "crossed"
            if (
                abs(self.vehicle.v) < 0.05
                and self.vehicle.x < 0.38
                and 0.82 <= self.vehicle.y <= 1.12
            ):
                self.ped_yielded = True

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
        on_mound, mound_heave_m, mound_pitch_deg = self._compute_mound_perturbation()
        tof_min_range_m, tof_ranges_m = self._compute_tof_scan()
        ped_hit = False
        if self.track.get("pedestrians"):
            ped_hit = self.vehicle.clearance_to_circle(self.ped_x, self.ped_y, self.ped_radius) < 0.0
        post_hit, min_post_clearance, _ = self.referee.evaluate_static_posts(self.vehicle)
        wheels_off_road, off_road_excursion_m, _ = self.referee.evaluate_track_keeping(self.vehicle)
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
            fog_seed=self.fog_seed,
            fog_obstacles=[FogObstacleState(**obs) for obs in self.fog_obstacles_live],
            bay_seed=self.bay_seed,
            bay_numbers=list(self.bay_numbers),
            obstacle_hit=obstacle_hit,
            min_obstacle_clearance_m=min_clearance,
            on_bumpy_road=on_bumpy,
            bump_pitch_deg=round(
                max(-8.0, min(8.0, bump_pitch_deg + mound_pitch_deg + self.vehicle.body_pitch_dyn_deg)),
                3,
            ),
            bump_roll_deg=round(
                max(-8.0, min(8.0, bump_roll_deg + self.vehicle.body_roll_dyn_deg)),
                3,
            ),
            bump_heave_m=round(bump_heave_m + mound_heave_m, 5),
            pedestrian_x_m=round(self.ped_x, 4),
            pedestrian_y_m=round(self.ped_y, 4),
            pedestrian_state=self.ped_state,
            pedestrian_hit=ped_hit,
            pedestrian_yielded=self.ped_yielded,
            on_low_mound=on_mound,
            tof_min_range_m=tof_min_range_m,
            tof_ranges_m=tof_ranges_m,
            yaw_rate_rad_s=round(self.last_yaw_rate_rad_s, 4),
            vx_mps=round(self.vehicle.vx, 4),
            vy_mps=round(self.vehicle.vy, 4),
            slip_angle_deg=round(self.vehicle.slip_angle_deg, 2),
            ax_mps2=round(self.vehicle.ax, 3),
            ay_mps2=round(self.vehicle.ay, 3),
            steer_fl_deg=round(math.degrees(self.vehicle.steer_fl), 2),
            steer_fr_deg=round(math.degrees(self.vehicle.steer_fr), 2),
            servo_horn_deg=round(self.vehicle.servo_horn_deg, 3),
            wheel_angle_fl_rad=round(self.vehicle.wheel_angle_fl_rad, 4),
            wheel_angle_fr_rad=round(self.vehicle.wheel_angle_fr_rad, 4),
            wheel_angle_rl_rad=round(self.vehicle.wheel_angle_rl_rad, 4),
            wheel_angle_rr_rad=round(self.vehicle.wheel_angle_rr_rad, 4),
            motor_rpm_l=round(self.vehicle.omega_rl * self.vehicle_params.gear_ratio * (60.0 / (2.0 * math.pi)), 1),
            motor_rpm_r=round(self.vehicle.omega_rr * self.vehicle_params.gear_ratio * (60.0 / (2.0 * math.pi)), 1),
            motor_current_l_a=round(self.vehicle.motor_current_l_a, 3),
            motor_current_r_a=round(self.vehicle.motor_current_r_a, 3),
            motor_torque_l_nm=round(self.vehicle.motor_torque_l_nm, 4),
            motor_torque_r_nm=round(self.vehicle.motor_torque_r_nm, 4),
            wheel_slip_l=round(self.vehicle.wheel_slip_l, 4),
            wheel_slip_r=round(self.vehicle.wheel_slip_r, 4),
            surface_mu=round(self.vehicle.surface_mu, 3),
            friction_usage_pct=self.vehicle.friction_usage_pct,
            traction_limited=self.vehicle.traction_limited,
            post_hit=post_hit,
            min_post_clearance_m=min_post_clearance,
            wheels_off_road=wheels_off_road,
            off_road_excursion_m=off_road_excursion_m,
            park_obb_inside_pct=float(self.referee.parking.get("obb_inside_pct", 0.0)),
            park_heading_err_deg=float(self.referee.parking.get("heading_error_deg", 0.0)),
            referee_verdict=self.referee.verdict,
            referee_violations=self.referee.violation_count,
            referee_warnings=self.referee.warning_count,
        )

    def step(self) -> VehicleStateFrame:
        self._update_fog_obstacles()
        parked_flag = False
        if self.agent_id == "demo_autopilot":
            cmd, stage, pct, parked_flag = self.demo_agent.evaluate(
                self.vehicle.x, self.vehicle.y, self.vehicle.yaw, self.dt_s
            )
            self.demo_stage = stage
            self.demo_progress_pct = pct
            if (
                self.ped_state == "crossing"
                and self.ped_x > 0.06
                and self.vehicle.x < 0.36
                and 0.88 <= self.vehicle.y <= 1.12
            ):
                cmd = cmd.model_copy(update={"target_v_mps": 0.0})
                self.demo_stage = "⓪ 斑马线礼让行人 (V01 01:26)"
        elif self.agent_id in ("external_hil", "algo_v1_vision", "algo_v2_vision", "algo_v3_vision"):
            cmd = self.hil_agent.step(self.dt_s)
            self.demo_stage = (
                self.algo_v1_status
                if self.agent_id in ("algo_v1_vision", "algo_v2_vision", "algo_v3_vision")
                else "外部双端联调 (RTOS+Linux)"
            )
        else:
            cmd = self.manual_agent.step(self.dt_s)
            self.demo_stage = "手动试驾"

        _, _, on_bumpy, _, _, _ = self._check_obstacles_and_bumps()
        on_mound, _, mound_pitch_deg = self._compute_mound_perturbation()
        cur_road_id, _ = self._classify_location(self.vehicle.x, self.vehicle.y)
        vp = self.vehicle_params
        if on_bumpy:
            surface_mu, rolling_rr = vp.mu_bumpy, vp.c_rr_bumpy
        elif on_mound:
            surface_mu, rolling_rr = vp.mu_mound, vp.c_rr_mound
        elif cur_road_id == "off_road":
            surface_mu, rolling_rr = vp.mu_offroad, vp.c_rr_offroad
        else:
            surface_mu, rolling_rr = vp.mu_track, vp.c_rr_track
        grade_rad = math.radians(mound_pitch_deg)

        self.last_yaw_rate_rad_s = self.vehicle.step(
            cmd.target_v_mps,
            cmd.target_steer_rad,
            self.dt_s,
            surface_mu=surface_mu,
            rolling_rr=rolling_rr,
            grade_rad=grade_rad,
        )
        self.step_count += 1
        self.time_s = round(self.step_count * self.dt_s, 4)
        self._update_pedestrian()

        road_id, _ = self._classify_location(self.vehicle.x, self.vehicle.y)
        self._update_dwell(road_id, parked_flag)
        if self.dwell_status == "completed" and self.agent_id in (
            "demo_autopilot",
            "algo_v1_vision",
            "algo_v2_vision",
            "algo_v3_vision",
        ):
            self.running = False

        self.last_frame = self._build_frame()
        task_cur = self._task_provider() if self._task_provider is not None else None
        prev_viol = self.referee.violation_count
        self.referee.tick(self.last_frame, self.vehicle, task_current=task_cur)
        if self.auto_pause_on_violation and self.running and self.referee.violation_count > prev_viol:
            self.running = False
            latest_viol = next(
                (ev for ev in reversed(self.referee.events) if ev.severity in ("violation", "critical")),
                None,
            )
            self.last_auto_pause_reason = latest_viol.message if latest_viol else "检测到裁判违规"
        self.last_frame = self.last_frame.model_copy(
            update={
                "running": self.running,
                "park_obb_inside_pct": float(self.referee.parking.get("obb_inside_pct", 0.0)),
                "park_heading_err_deg": float(self.referee.parking.get("heading_error_deg", 0.0)),
                "referee_verdict": self.referee.verdict,
                "referee_violations": self.referee.violation_count,
                "referee_warnings": self.referee.warning_count,
            }
        )
        return self.last_frame
