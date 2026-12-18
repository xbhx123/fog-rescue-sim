"""Clean 50 Hz simulation engine focused on track topology inspection and manual driving."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from backend.agents import ManualKeyboardAgent
from backend.core.vehicle import AckermannVehicle, VehicleParams
from backend.schema.coords import arena2d_to_yup3d
from backend.schema.models import ManualInput, VehicleStateFrame
from backend.track import load_and_build_track


class SimulationEngine:
    """Drives AckermannVehicle over track_v1 topology and classifies active road/zone."""

    def __init__(self, track_path: Path, dt_s: float = 0.02) -> None:
        self.track_path = track_path
        self.dt_s = dt_s
        self.track, self.validation = load_and_build_track(track_path)
        self.arena_w = float(self.track["arena"]["inner_width_m"])
        self.arena_h = float(self.track["arena"]["inner_height_m"])

        self.agent = ManualKeyboardAgent()
        self.running = False
        self.spawn_map: dict[str, dict[str, Any]] = {
            sp["id"]: sp for sp in self.track.get("spawn_points", [])
        }
        default_spawn = self.track["spawn_points"][0]["id"] if self.track.get("spawn_points") else "origin"
        self.vehicle = AckermannVehicle(x=0.36, y=1.45, yaw=1.5708, params=VehicleParams())
        self.reset(default_spawn)

    def reload_track(self) -> None:
        self.track, self.validation = load_and_build_track(self.track_path)
        self.arena_w = float(self.track["arena"]["inner_width_m"])
        self.arena_h = float(self.track["arena"]["inner_height_m"])
        self.spawn_map = {sp["id"]: sp for sp in self.track.get("spawn_points", [])}

    def reset(self, spawn_id: str | None = None) -> VehicleStateFrame:
        self.step_count = 0
        self.time_s = 0.0
        self.agent.reset()

        if spawn_id and spawn_id in self.spawn_map:
            self.active_spawn_id = spawn_id
            sp = self.spawn_map[spawn_id]
            x0, y0, yaw0 = float(sp["x_m"]), float(sp["y_m"]), float(sp["yaw_rad"])
        elif hasattr(self, "active_spawn_id") and self.active_spawn_id in self.spawn_map:
            sp = self.spawn_map[self.active_spawn_id]
            x0, y0, yaw0 = float(sp["x_m"]), float(sp["y_m"]), float(sp["yaw_rad"])
        else:
            self.active_spawn_id = "default"
            x0, y0, yaw0 = 0.36, 1.45, 1.5708

        self.vehicle = AckermannVehicle(x=x0, y=y0, yaw=yaw0, v=0.0, steer=0.0, params=VehicleParams())
        self.last_frame = self._build_frame()
        return self.last_frame

    def teleport(self, spawn_id: str) -> VehicleStateFrame:
        if spawn_id not in self.spawn_map:
            raise KeyError(f"Unknown spawn_id: {spawn_id}")
        return self.reset(spawn_id)

    def set_manual_input(self, manual: ManualInput) -> None:
        self.agent.set_input(manual)

    def _classify_location(self, x: float, y: float) -> tuple[str, str]:
        """Return (active_road_id, current_zone)."""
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

    def _build_frame(self) -> VehicleStateFrame:
        x3d, y3d, z3d = arena2d_to_yup3d(self.vehicle.x, self.vehicle.y, 0.0, self.arena_h)
        road_id, zone = self._classify_location(self.vehicle.x, self.vehicle.y)
        return VehicleStateFrame(
            step=self.step_count,
            running=self.running,
            time_s=round(self.time_s, 4),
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
        )

    def step(self) -> VehicleStateFrame:
        cmd = self.agent.step(self.dt_s)
        self.vehicle.step(cmd.target_v_mps, cmd.target_steer_rad, self.dt_s)
        self.step_count += 1
        self.time_s = round(self.step_count * self.dt_s, 4)
        self.last_frame = self._build_frame()
        return self.last_frame
