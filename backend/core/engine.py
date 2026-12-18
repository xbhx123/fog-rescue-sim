"""Deterministic simulation engine tying together vehicle physics, sensors,
fog/dynamic world, delayed display pipeline, anti-leakage observations, and dual-clock events.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

from backend.agents import BaseAgent, ManualKeyboardAgent, create_agent
from backend.core.sensors import ImuOdometry, RangeSensorArray
from backend.core.vehicle import AckermannVehicle, VehicleParams
from backend.core.world import DynamicObjectsEngine, FogField, TraversableTerrain
from backend.referee.events import EventBus22
from backend.referee.scoring import FogRescue22Scorer
from backend.schema.coords import arena2d_to_yup3d, wrap_angle
from backend.schema.models import (
    FrameState,
    ImuOdometryPacket,
    ManualInput,
    ObservationPacket,
    SimConfigUpdate,
)
from backend.vision_sim.pipeline import DisplayDelayPipeline


class SimulationEngine:
    """Deterministic 50 Hz simulation core with strict truth/display/agent isolation."""

    def __init__(
        self,
        scene_path: Path,
        agent_id: str = "fused_vision_tof_imu",
        dt_s: float = 0.02,
    ) -> None:
        self.scene_path = scene_path
        self.root_dir = scene_path.parent.parent
        self.scene: dict[str, Any] = json.loads(scene_path.read_text(encoding="utf-8"))
        self.dt_s = dt_s
        self.centerline = self._load_centerline(self.root_dir / self.scene["virtual_road"]["sample_csv"])

        self.arena_w = float(self.scene["arena"]["inner_width_m"])
        self.arena_h = float(self.scene["arena"]["inner_height_m"])
        self.obstacles: list[dict[str, Any]] = self.scene["physical_obstacles"]

        tof_cfg = self.scene["sensor_config"]["tof_array"]
        self.tof = RangeSensorArray(
            mount_offset_x_m=tof_cfg["mount_offset_x_m"],
            mount_offset_y_m=tof_cfg["mount_offset_y_m"],
            fov_deg=tof_cfg["fov_deg"],
            num_beams=tof_cfg["num_beams"],
            min_range_m=tof_cfg["min_range_m"],
            max_range_m=tof_cfg["max_range_m"],
            noise_std_m=tof_cfg["noise_std_m"],
        )
        self.fog_field = FogField(self.scene["fog_zones"])
        self.terrain = TraversableTerrain(self.scene["traversable_terrain"])
        self.dynamic_engine = DynamicObjectsEngine(self.scene.get("xverse_objects", {}), self.arena_h)

        self.fog_enabled = True
        self.display_pipeline = DisplayDelayPipeline(
            delay_ms=int(self.scene["display_config"]["display_delay_ms"]),
            screen_degradation=False,
            layout_mode="portrait",
        )
        self.event_bus = EventBus22()
        self.scorer = FogRescue22Scorer()

        self.agent_id = agent_id
        self.agent: BaseAgent = create_agent(agent_id)
        self.running = False

        self.vehicle = AckermannVehicle(x=0.72, y=0.62, yaw=0.0, v=0.0, steer=0.0, params=VehicleParams())
        self.imu_odom = ImuOdometry(x0=0.72, y0=0.62, yaw0=0.0)
        self.reset()

    @staticmethod
    def _load_centerline(csv_path: Path) -> list[dict[str, float]]:
        pts: list[dict[str, float]] = []
        with csv_path.open("r", encoding="utf-8", newline="") as f:
            for row in csv.DictReader(f):
                pts.append(
                    {
                        "s": float(row["s_m"]),
                        "x": float(row["x_m"]),
                        "y": float(row["y_m"]),
                        "heading": float(row["heading_rad"]),
                        "curvature": float(row["curvature_inv_m"]),
                    }
                )
        return pts

    def _nearest_track(self, x: float, y: float) -> tuple[int, float, float]:
        best_i = 0
        best_d2 = float("inf")
        n = len(self.centerline) - 1
        for i in range(n):
            dx = x - self.centerline[i]["x"]
            dy = y - self.centerline[i]["y"]
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_i = i
        p = self.centerline[best_i]
        nx = -math.sin(p["heading"])
        ny = math.cos(p["heading"])
        cte = (x - p["x"]) * nx + (y - p["y"]) * ny
        return best_i, cte, p["s"]

    def _lookahead_heading_err(
        self, x: float, y: float, yaw: float, nearest_i: int, lookahead_m: float = 0.34
    ) -> float:
        n = len(self.centerline) - 1
        s0 = self.centerline[nearest_i]["s"]
        total_s = self.centerline[-1]["s"]
        target = self.centerline[nearest_i]
        for step in range(1, n):
            idx = (nearest_i + step) % n
            if ((self.centerline[idx]["s"] - s0) % total_s) >= lookahead_m:
                target = self.centerline[idx]
                break
        target_angle = math.atan2(target["y"] - y, target["x"] - x)
        return wrap_angle(target_angle - yaw)

    def reset(self) -> FrameState:
        self.step_count = 0
        self.referee_time_s = 0.0
        self.whiteout_frame_count = 0
        self.min_clearance_seen = float("inf")
        self.was_in_fog = False
        self.collided_stop = False
        self.last_ctrl_state = "READY"
        self.last_yaw_rate = 0.0

        init_v = 0.0 if self.agent_id == "manual_keyboard" else 0.55
        self.vehicle = AckermannVehicle(x=0.72, y=0.62, yaw=0.0, v=init_v, steer=0.0, params=VehicleParams())
        self.imu_odom.reset(0.72, 0.62, 0.0)
        self.tof.reset()
        self.display_pipeline.reset()
        self.event_bus.reset()
        self.agent.reset()

        self.last_frame = self._build_frame(
            imu_pkt=ImuOdometryPacket(
                speed_mps=init_v,
                yaw_rate_rad_s=0.0,
                odom_x_m=0.72,
                odom_y_m=0.62,
                odom_yaw_rad=0.0,
                imu_vibration_g=0.0,
            ),
        )
        return self.last_frame

    def select_agent(self, agent_id: str) -> FrameState:
        self.agent_id = agent_id
        self.agent = create_agent(agent_id)
        return self.reset()

    def update_config(self, cfg: SimConfigUpdate) -> dict[str, Any]:
        if cfg.display_delay_ms is not None:
            self.display_pipeline.delay_ms = cfg.display_delay_ms
        if cfg.fog_enabled is not None:
            self.fog_enabled = cfg.fog_enabled
        if cfg.screen_degradation is not None:
            self.display_pipeline.screen_degradation = cfg.screen_degradation
        if cfg.layout_mode is not None:
            self.display_pipeline.layout_mode = cfg.layout_mode
        return self.display_pipeline.config_dict() | {"fog_enabled": self.fog_enabled}

    def set_manual_input(self, manual: ManualInput) -> None:
        if isinstance(self.agent, ManualKeyboardAgent):
            self.agent.set_input(manual)

    def _build_frame(self, imu_pkt: ImuOdometryPacket) -> FrameState:
        t_ref = self.referee_time_s
        nearest_i, cte, s_m = self._nearest_track(self.vehicle.x, self.vehicle.y)
        fog_alpha, visual_conf, fog_id = self.fog_field.evaluate(
            self.vehicle.x, self.vehicle.y, enabled=self.fog_enabled
        )
        if fog_alpha >= 0.95:
            self.whiteout_frame_count += 1

        sensor_origin, readings, hit_ids = self.tof.scan(self.vehicle, self.obstacles)
        front_hits = [r for r in readings if r.hit and abs(r.angle_local_rad) <= math.radians(24.0)]
        min_front_tof = min((r.distance_m for r in front_hits), default=self.tof.max_range_m)

        clearances = [
            (str(obs["id"]), self.vehicle.clearance_to_circle(obs["x_m"], obs["y_m"], obs["radius_m"]))
            for obs in self.obstacles
            if obs.get("collidable", True)
        ]
        min_cyl_id, min_cyl_clr = min(clearances, key=lambda kv: kv[1])
        self.min_clearance_seen = min(self.min_clearance_seen, min_cyl_clr)
        in_bounds = self.vehicle.within_bounds(self.arena_w, self.arena_h)

        active_terrains, vib_g = self.terrain.check(self.vehicle.x, self.vehicle.y)
        dyn_objs = self.dynamic_engine.evaluate(t_ref)

        disp = self.display_pipeline.push_and_sample(
            t_ref,
            {
                "x": round(self.vehicle.x, 4),
                "y": round(self.vehicle.y, 4),
                "yaw": round(self.vehicle.yaw, 4),
                "fog_alpha": round(fog_alpha, 4),
                "visual_confidence": round(visual_conf, 4),
                "cte": round(cte, 4),
                "heading_err": round(wrap_angle(self.vehicle.yaw - self.centerline[nearest_i]["heading"]), 4),
                "curvature": round(self.centerline[nearest_i]["curvature"], 4),
                "lookahead_err": round(
                    self._lookahead_heading_err(
                        self.vehicle.x,
                        self.vehicle.y,
                        self.vehicle.yaw,
                        nearest_i,
                        lookahead_m=0.26 if abs(self.centerline[nearest_i]["curvature"]) > 0.3 else 0.34,
                    ),
                    4,
                ),
            },
        )
        t_disp = disp["display_time_s"]

        # Log dual-clock factual events
        in_fog = fog_alpha > 0.05
        is_whiteout = fog_alpha >= 0.95
        self.event_bus.update_edge_state(
            "fog_zone", in_fog, "enter_fog", "exit_fog", t_ref, t_disp, {"zone_id": fog_id}
        )
        self.event_bus.update_edge_state(
            "whiteout", is_whiteout, "whiteout_start", "whiteout_end", t_ref, t_disp, {"fog_alpha": round(fog_alpha, 3)}
        )
        if self.was_in_fog and not in_fog and visual_conf >= 0.85:
            self.event_bus.record("visual_recovered", t_ref, t_disp, {"s_m": round(s_m, 3)})
        self.was_in_fog = in_fog

        tof_close = any(r.hit and r.distance_m <= 0.85 for r in front_hits)
        self.event_bus.update_edge_state(
            "tof_detect",
            tof_close,
            "cylinder_detected",
            None,
            t_ref,
            t_disp,
            {"targets": hit_ids, "min_range_m": round(min_front_tof, 3)},
        )
        self.event_bus.update_edge_state(
            f"col_{min_cyl_id}",
            min_cyl_clr <= 0.0,
            "cylinder_collision",
            None,
            t_ref,
            t_disp,
            {"obstacle_id": min_cyl_id, "clearance_m": round(min_cyl_clr, 4)},
        )
        self.event_bus.update_edge_state(
            "boundary",
            not in_bounds,
            "boundary_touch",
            None,
            t_ref,
            t_disp,
            {"x": round(self.vehicle.x, 3), "y": round(self.vehicle.y, 3)},
        )
        active_ids = {tr["id"] for tr in active_terrains}
        for tr in self.scene["traversable_terrain"]:
            tid = tr["id"]
            self.event_bus.update_edge_state(
                f"terrain_{tid}",
                tid in active_ids,
                "terrain_enter",
                "terrain_exit",
                t_ref,
                t_disp,
                {"terrain_id": tid, "kind": tr["kind"]},
            )
        for dobj in dyn_objs:
            if dobj.kind == "pedestrian":
                ped_clr = self.vehicle.clearance_to_circle(dobj.x_m, dobj.y_m, dobj.radius_m)
                self.event_bus.update_edge_state(
                    f"ped_{dobj.id}",
                    ped_clr <= 0.0,
                    "pedestrian_conflict",
                    None,
                    t_ref,
                    t_disp,
                    {"object_id": dobj.id, "clearance_m": round(ped_clr, 4)},
                )

        # Build anti-leakage ObservationPacket
        disp_vis = float(disp["visual_confidence"])
        vis_clear = disp_vis >= 0.25
        self.last_observation = ObservationPacket(
            display_time_s=t_disp,
            visual_confidence=disp_vis,
            fog_alpha=float(disp["fog_alpha"]),
            visual_cross_track_error_m=disp["cte"] if vis_clear else None,
            visual_heading_error_rad=disp["heading_err"] if vis_clear else None,
            visual_lookahead_heading_err_rad=disp["lookahead_err"] if vis_clear else None,
            visual_road_curvature_inv_m=disp["curvature"] if vis_clear else None,
            tof_readings=readings,
            imu_odom=ImuOdometryPacket(
                speed_mps=imu_pkt.speed_mps,
                yaw_rate_rad_s=imu_pkt.yaw_rate_rad_s,
                odom_x_m=imu_pkt.odom_x_m,
                odom_y_m=imu_pkt.odom_y_m,
                odom_yaw_rad=imu_pkt.odom_yaw_rad,
                imu_vibration_g=round(vib_g, 3),
            ),
        )

        self.last_min_cyl_clr = min_cyl_clr

        x3d, y3d, z3d = arena2d_to_yup3d(self.vehicle.x, self.vehicle.y, 0.0, self.arena_h)
        dx3d, dy3d, dz3d = arena2d_to_yup3d(disp["x"], disp["y"], 0.0, self.arena_h)
        metrics = self.scorer.training_metrics(
            self.event_bus.events,
            self.min_clearance_seen,
            t_ref,
            t_disp,
            self.whiteout_frame_count,
        )

        return FrameState(
            step=self.step_count,
            running=self.running,
            agent_id=self.agent_id,
            referee_time_s=round(t_ref, 4),
            display_time_s=t_disp,
            x_m=round(self.vehicle.x, 4),
            y_m=round(self.vehicle.y, 4),
            yaw_rad=round(self.vehicle.yaw, 4),
            x_3d=round(x3d, 4),
            y_3d=round(y3d, 4),
            z_3d=round(z3d, 4),
            v_mps=round(self.vehicle.v, 4),
            steer_deg=round(math.degrees(self.vehicle.steer), 2),
            obb_2d=[(round(px, 4), round(py, 4)) for px, py in self.vehicle.obb_corners()],
            display_x_m=disp["x"],
            display_y_m=disp["y"],
            display_yaw_rad=disp["yaw"],
            display_x_3d=round(dx3d, 4),
            display_y_3d=round(dy3d, 4),
            display_z_3d=round(dz3d, 4),
            display_fog_alpha=disp["fog_alpha"],
            display_visual_confidence=disp_vis,
            fog_alpha=round(fog_alpha, 4),
            visual_confidence=round(visual_conf, 4),
            min_front_tof_m=round(min_front_tof, 4),
            min_cylinder_clearance_m=round(min_cyl_clr, 4),
            in_bounds=in_bounds,
            imu_vibration_g=round(vib_g, 3),
            ctrl_state=self.last_ctrl_state,
            sensor_origin_2d=sensor_origin,
            tof_readings=readings,
            dynamic_objects=dyn_objs,
            official_score=self.scorer.official_score(self.event_bus.events),
            config=self.display_pipeline.config_dict() | {"fog_enabled": self.fog_enabled},
            metrics=metrics,
            events=list(self.event_bus.events),
        )

    def step(self) -> FrameState:
        """Advance simulation by one fixed step (dt_s = 0.02 s)."""
        if self.last_min_cyl_clr <= 0.0 and self.agent_id != "manual_keyboard":
            self.collided_stop = True
        if self.collided_stop:
            cmd_v = 0.0
            cmd_steer = 0.0
            self.last_ctrl_state = "COLLIDED_STOP"
        else:
            cmd = self.agent.step(self.last_observation, self.dt_s)
            cmd_v = cmd.target_v_mps
            cmd_steer = cmd.target_steer_rad
            self.last_ctrl_state = cmd.ctrl_state

        self.last_yaw_rate = self.vehicle.step(cmd_v, cmd_steer, self.dt_s)
        self.step_count += 1
        self.referee_time_s = round(self.step_count * self.dt_s, 4)

        _, vib_g_next = self.terrain.check(self.vehicle.x, self.vehicle.y)
        imu_next = self.imu_odom.step(self.vehicle.v, self.last_yaw_rate, self.dt_s, vib_g_next)
        self.last_frame = self._build_frame(imu_pkt=imu_next)
        return self.last_frame
