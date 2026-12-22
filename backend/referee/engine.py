"""Authoritative dual-clock competition referee engine (factual events, no invented penalties)."""

from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Literal

from backend.referee.geometry import (
    StaticPostCollider,
    TrackRoadSurface,
    bay_heading_metrics,
    collect_static_posts,
    obb_clearance_to_circle,
    obb_rect_containment,
    wheel_contact_points,
)

RefereeProfile = Literal["standard", "strict"]
EventSeverity = Literal["info", "warning", "violation", "critical"]

MAX_EVENTS = 300

SECTOR_DEFS: tuple[tuple[str, str], ...] = (
    ("S1_START", "出发区"),
    ("S2_CROSSWALK", "斑马线通过"),
    ("S3_FOG_ENTRY", "雾区入口"),
    ("S4_FOG_EXIT", "雾区出口"),
    ("S5_EAST_STRAIGHT", "右外直道"),
    ("S6_SOUTH_HINT", "底直道提示区"),
    ("S7_INNER_BRANCH", "内下支路/颠簸"),
    ("S8_PARKING_CORRIDOR", "车位通道"),
)


def _match_sector(x: float, y: float) -> int | None:
    if x < 0.45 and 0.72 <= y < 1.38:
        return 0
    if x < 0.45 and y >= 1.38:
        return 1
    if 0.95 <= x <= 1.40 and y >= 2.02:
        return 2
    if x >= 2.15 and y >= 2.02:
        return 3
    if x >= 2.75 and y <= 1.45:
        return 4
    if x <= 1.15 and y <= 0.42:
        return 5
    if 0.85 <= x <= 2.38 and 0.45 <= y <= 0.90:
        return 6
    if x <= 2.08 and 1.54 <= y <= 1.92:
        return 7
    return None


@dataclass
class RefereeEvent:
    seq: int
    sim_time_s: float
    wall_time_s: float
    wall_ts_iso: str
    step: int
    code: str
    severity: EventSeverity
    message: str
    pose: list[float] = field(default_factory=list)
    details: dict[str, Any] = field(default_factory=dict)


class RefereeEngine:
    """Tracks dual-clock factual events, 8-sector progress, clearances and parking precision."""

    def __init__(self, track: dict[str, Any], vehicle_params: Any, profile: RefereeProfile = "standard") -> None:
        self.track = track
        self.vehicle_params = vehicle_params
        self.profile: RefereeProfile = profile
        self.road_surface = TrackRoadSurface(track)
        self._qr_boards_override: list[dict[str, Any]] | None = None
        self.static_posts: list[StaticPostCollider] = collect_static_posts(track, None)
        self.reset("demo_start", "demo_autopilot", "4", vehicle_params)

    def refresh_track(self, track: dict[str, Any]) -> None:
        self.track = track
        self.road_surface = TrackRoadSurface(track)
        self.static_posts = collect_static_posts(track, self._qr_boards_override)

    def set_qr_posts(self, qr_boards: list[dict[str, Any]] | None) -> None:
        self._qr_boards_override = qr_boards
        self.static_posts = collect_static_posts(self.track, qr_boards)

    def set_profile(self, profile: RefereeProfile) -> None:
        if profile not in ("standard", "strict"):
            raise ValueError(f"Unknown referee profile: {profile}")
        self.profile = profile
        self._recompute_verdict()

    def reset(
        self,
        spawn_id: str,
        agent_id: str,
        target_bay: str,
        vehicle_params: Any,
        task_info: dict[str, Any] | None = None,
    ) -> None:
        self.vehicle_params = vehicle_params
        self.spawn_id = spawn_id
        self.agent_id = agent_id
        self.target_bay = str(target_bay)
        self.partial_run = spawn_id not in ("demo_start", "start_crosswalk", "")

        self._wall_t0 = time.monotonic()
        self._last_sim_t = 0.0
        self._last_step = -1
        self._event_seq = 0
        self.events: list[RefereeEvent] = []

        self.vehicle_spec_ok = (
            vehicle_params.length_m <= 0.3001
            and vehicle_params.width_m <= 0.3001
            and vehicle_params.height_m <= 0.1501
        )

        # Sector progression
        self.sector_times: list[float | None] = [None] * len(SECTOR_DEFS)
        self.sector_splits: list[float | None] = [None] * len(SECTOR_DEFS)
        self._highest_sector = -1
        self.skipped_sectors: list[str] = []

        # Pedestrian audit
        self.pedestrian_status = "waiting"  # waiting | crossing | yielded_clean | failed_yield | collision
        self._prev_ped_state = "waiting"
        self._ped_stopped_before_cw = False
        self._ped_fail_yield_emitted = False
        self._ped_yield_ok_emitted = False
        self._prev_ped_hit = False
        self.pedestrian_hits = 0

        # Collisions & near-misses
        self.fog_hits = 0
        self.fog_near_misses = 0
        self.fog_contact_time_s = 0.0
        self.min_fog_clearance_m = 9.99
        self._prev_fog_hit = False
        self._last_near_miss_t = -10.0

        self.post_hits = 0
        self.post_contact_time_s = 0.0
        self.min_post_clearance_m = 9.99
        self.hit_post_ids: list[str] = []
        self._prev_post_hit = False

        # Track keeping & boundary
        self.arena_oob_events = 0
        self.arena_oob_time_s = 0.0
        self._prev_in_bounds = True

        self.off_road_events = 0
        self.off_road_time_s = 0.0
        self.wheel_off_road_time_s = 0.0
        self.max_excursion_m = 0.0
        self._prev_centroid_off = False
        self._strict_offroad_violated = False

        # Parking & FRS-1 task mirror
        self._mirrored_task_completed: set[int] = set()
        self._mirrored_task_violations: set[str] = set()
        self._park_event_emitted = False
        self.task_done = False
        self.task_violations: list[str] = []
        self.run_completed = False

        expected_bay, expected_mode, task_applicable = self._resolve_expectations(task_info)
        self.parking: dict[str, Any] = {
            "bay_label": None,
            "expected_bay": expected_bay,
            "bay_correct": None,
            "actual_park_mode": None,
            "expected_park_mode": expected_mode,
            "park_mode_ok": None,
            "task_applicable": task_applicable,
            "obb_inside_pct": 0.0,
            "all_corners_in_bay": False,
            "max_protrusion_mm": 0.0,
            "center_offset_x_mm": 0.0,
            "center_offset_y_mm": 0.0,
            "heading_error_deg": 0.0,
            "dwell_status": "none",
            "bay_rect": None,
            "obb_2d": [],
        }

        self.checklist: list[dict[str, str]] = []
        self.verdict = "running"
        self.violation_count = 0
        self.warning_count = 0

        if not self.vehicle_spec_ok:
            self._emit(
                "VEHICLE_OVERSIZE",
                "violation",
                f"车辆尺寸超出 30×30×15cm 规范 ({vehicle_params.length_m*100:.1f}×{vehicle_params.width_m*100:.1f}×{vehicle_params.height_m*100:.1f} cm)",
                sim_time_s=0.0,
                step=0,
            )
        self._emit(
            "RUN_START",
            "info",
            f"开始评估（{agent_id} · 目标 {target_bay} 号位 · {self.profile}{' · 传送部分路段' if self.partial_run else ''}）",
            sim_time_s=0.0,
            step=0,
        )
        self._recompute_verdict()

    def _emit(
        self,
        code: str,
        severity: EventSeverity,
        message: str,
        *,
        sim_time_s: float,
        step: int,
        pose: list[float] | None = None,
        details: dict[str, Any] | None = None,
    ) -> None:
        self._event_seq += 1
        ev = RefereeEvent(
            seq=self._event_seq,
            sim_time_s=round(sim_time_s, 3),
            wall_time_s=round(max(0.0, time.monotonic() - self._wall_t0), 3),
            wall_ts_iso=datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            step=step,
            code=code,
            severity=severity,
            message=message,
            pose=pose or [],
            details=details or {},
        )
        if len(self.events) >= MAX_EVENTS:
            self.events.pop(0)
        self.events.append(ev)

    def evaluate_static_posts(self, vehicle: Any) -> tuple[bool, float, str | None]:
        """Compute exact OBB clearance against all static sign/gate posts."""
        p = vehicle.params
        front = p.wheelbase_m + p.front_overhang_m
        hw = 0.5 * p.width_m
        min_clr = 9.99
        hit_id: str | None = None
        for post in self.static_posts:
            clr = obb_clearance_to_circle(
                vehicle.x,
                vehicle.y,
                vehicle.yaw,
                p.rear_overhang_m,
                front,
                hw,
                post.x_m,
                post.y_m,
                post.radius_m,
            )
            if clr < min_clr:
                min_clr = clr
                if clr < 0.0:
                    hit_id = post.id
        return hit_id is not None, round(min_clr, 4), hit_id

    def evaluate_track_keeping(self, vehicle: Any) -> tuple[int, float, bool]:
        """Return (wheels_off_road, max_excursion_m, centroid_off_road)."""
        p = vehicle.params
        pts = wheel_contact_points(vehicle.x, vehicle.y, vehicle.yaw, p.wheelbase_m, p.track_width_m)
        wheels_off = 0
        max_exc = 0.0
        for wx, wy in pts:
            exc, _ = self.road_surface.point_signed_excursion(wx, wy)
            if exc > 1e-4:
                wheels_off += 1
                if exc > max_exc:
                    max_exc = exc
        c_exc, _ = self.road_surface.point_signed_excursion(vehicle.x, vehicle.y)
        centroid_off = c_exc > 1e-4
        if c_exc > max_exc:
            max_exc = c_exc
        return wheels_off, round(max_exc, 4), centroid_off

    def _resolve_expectations(self, task_info: dict[str, Any] | None) -> tuple[str, str | None, bool]:
        if self.agent_id == "demo_autopilot":
            return self.target_bay, "forward", False
        if task_info and isinstance(task_info.get("plan"), dict):
            plan = task_info["plan"]
            steps = plan.get("steps") or []
            final_steps = [s for s in steps if s.get("action") == "final_bay"]
            if final_steps:
                return str(final_steps[-1].get("target", self.target_bay)), str(plan.get("park_mode", "forward")), True
        return self.target_bay, None, False

    def _find_parked_bay(self, x: float, y: float, obb: list[tuple[float, float]]) -> tuple[dict[str, Any], dict[str, Any]] | None:
        best: tuple[float, dict[str, Any], dict[str, Any]] | None = None
        for bay in self.track.get("parking_bays", []):
            rect = (float(bay["x0_m"]), float(bay["y0_m"]), float(bay["x1_m"]), float(bay["y1_m"]))
            metrics = obb_rect_containment(obb, rect)
            center_in = rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]
            if center_in or metrics["inside_ratio"] >= 0.45:
                score = metrics["inside_ratio"] + (0.5 if center_in else 0.0)
                if best is None or score > best[0]:
                    best = (score, bay, metrics)
        if best is None:
            return None
        return best[1], best[2]

    def _mirror_task(
        self,
        task_current: dict[str, Any] | None,
        *,
        sim_time_s: float,
        step: int,
        pose: list[float],
    ) -> None:
        expected_bay, expected_mode, task_applicable = self._resolve_expectations(task_current)
        self.parking["expected_bay"] = expected_bay
        self.parking["expected_park_mode"] = expected_mode
        self.parking["task_applicable"] = task_applicable
        if task_applicable and task_current and isinstance(task_current.get("ledger"), dict):
            ledger = task_current["ledger"]
            self.task_done = bool(ledger.get("done", False))
            self.task_violations = list(ledger.get("violations", []))
            for comp in ledger.get("completed", []):
                idx = int(comp.get("index", -1))
                if idx >= 0 and idx not in self._mirrored_task_completed:
                    self._mirrored_task_completed.add(idx)
                    self._emit(
                        "TASK_STEP_DONE",
                        "info",
                        f"完成 FRS-1 步骤 #{idx + 1}: {comp.get('action')} {comp.get('target', '')}".strip(),
                        sim_time_s=sim_time_s,
                        step=step,
                        pose=pose,
                    )
            for v in self.task_violations:
                if v not in self._mirrored_task_violations:
                    self._mirrored_task_violations.add(v)
                    self._emit(
                        "TASK_VIOLATION",
                        "violation",
                        v,
                        sim_time_s=sim_time_s,
                        step=step,
                        pose=pose,
                    )
        if self.task_done:
            self.run_completed = True

    def sync_task_state(self, task_current: dict[str, Any] | None, frame: Any) -> None:
        pose = [
            round(float(frame.x_m), 3),
            round(float(frame.y_m), 3),
            round(math.degrees(float(frame.yaw_rad)), 1),
        ]
        self._mirror_task(task_current, sim_time_s=float(frame.time_s), step=int(frame.step), pose=pose)
        self._recompute_verdict()

    def tick(self, frame: Any, vehicle: Any, task_current: dict[str, Any] | None = None) -> None:
        if frame.step == self._last_step and frame.step != 0:
            return
        sim_t = float(frame.time_s)
        dt = 0.0 if self._last_step < 0 else max(0.0, min(0.25, sim_t - self._last_sim_t))
        self._last_sim_t = sim_t
        self._last_step = int(frame.step)
        pose = [round(float(frame.x_m), 3), round(float(frame.y_m), 3), round(math.degrees(float(frame.yaw_rad)), 1)]

        # 1. Sector progression
        sec_idx = _match_sector(float(frame.x_m), float(frame.y_m))
        if sec_idx is not None and self.sector_times[sec_idx] is None:
            self.sector_times[sec_idx] = round(sim_t, 3)
            prev_t = 0.0
            if self._highest_sector >= 0 and self.sector_times[self._highest_sector] is not None:
                prev_t = self.sector_times[self._highest_sector] or 0.0
            self.sector_splits[sec_idx] = round(max(0.0, sim_t - prev_t), 3)
            code, label = SECTOR_DEFS[sec_idx]
            if not self.partial_run and sec_idx > self._highest_sector + 1:
                for miss in range(self._highest_sector + 1, sec_idx):
                    if self.sector_times[miss] is None:
                        mcode, mlabel = SECTOR_DEFS[miss]
                        if mcode not in self.skipped_sectors:
                            self.skipped_sectors.append(mcode)
                            sev: EventSeverity = "violation" if self.profile == "strict" else "warning"
                            self._emit(
                                "SECTOR_SKIPPED",
                                sev,
                                f"跳过扇区 {mlabel}（直接进入 {label}）",
                                sim_time_s=sim_t,
                                step=frame.step,
                                pose=pose,
                            )
            self._highest_sector = max(self._highest_sector, sec_idx)
            self._emit(
                "SECTOR_ENTER",
                "info",
                f"进入扇区 {label}（{code}）",
                sim_time_s=sim_t,
                step=frame.step,
                pose=pose,
                details={"sector": code, "split_s": self.sector_splits[sec_idx]},
            )

        # 2. Pedestrian & Crosswalk audit
        ped_state = str(frame.pedestrian_state)
        if ped_state == "crossing" and self._prev_ped_state != "crossing":
            self._emit(
                "PEDESTRIAN_TRIGGERED",
                "info",
                "行人开始横穿斑马线",
                sim_time_s=sim_t,
                step=frame.step,
                pose=pose,
            )
            if self.pedestrian_status == "waiting":
                self.pedestrian_status = "crossing"
        self._prev_ped_state = ped_state

        obb = [(float(p[0]), float(p[1])) for p in frame.obb_2d]
        if ped_state == "crossing" and float(frame.pedestrian_x_m) > 0.06:
            if (
                abs(float(frame.v_mps)) < 0.05
                and float(frame.x_m) < 0.42
                and 0.72 <= float(frame.y_m) <= 1.18
            ):
                self._ped_stopped_before_cw = True
            if obb and float(frame.x_m) < 0.36 and not self._ped_stopped_before_cw and not frame.pedestrian_yielded:
                y_front = max(p[1] for p in obb)
                y_rear = min(p[1] for p in obb)
                if y_front > 1.22 and y_rear < 1.35 and not self._ped_fail_yield_emitted:
                    self._ped_fail_yield_emitted = True
                    self.pedestrian_status = "failed_yield"
                    self._emit(
                        "PEDESTRIAN_FAIL_YIELD",
                        "violation",
                        "行人横穿期间未在斑马线前停车礼让",
                        sim_time_s=sim_t,
                        step=frame.step,
                        pose=pose,
                    )

        if (
            (float(frame.pedestrian_x_m) <= 0.08 or ped_state == "crossed")
            and (self._ped_stopped_before_cw or frame.pedestrian_yielded)
            and not self._ped_yield_ok_emitted
            and self.pedestrian_status != "collision"
            and self.pedestrian_status != "failed_yield"
        ):
            self._ped_yield_ok_emitted = True
            self.pedestrian_status = "yielded_clean"
            self._emit(
                "PEDESTRIAN_YIELD_OK",
                "info",
                "斑马线礼让行人通过完成",
                sim_time_s=sim_t,
                step=frame.step,
                pose=pose,
            )

        if frame.pedestrian_hit:
            if not self._prev_ped_hit:
                self.pedestrian_hits += 1
                self.pedestrian_status = "collision"
                self._emit(
                    "PEDESTRIAN_COLLISION",
                    "critical",
                    "与斑马线行人发生碰撞",
                    sim_time_s=sim_t,
                    step=frame.step,
                    pose=pose,
                )
        self._prev_ped_hit = bool(frame.pedestrian_hit)

        # 3. Fog obstacle collisions & near-misses
        fog_clr = float(frame.min_obstacle_clearance_m)
        if fog_clr < self.min_fog_clearance_m:
            self.min_fog_clearance_m = fog_clr
        if frame.obstacle_hit:
            self.fog_contact_time_s += dt
            if not self._prev_fog_hit:
                self.fog_hits += 1
                self._emit(
                    "FOG_OBSTACLE_COLLISION",
                    "critical",
                    f"碰撞雾区障碍柱（间隙 {fog_clr*1000:.0f} mm）",
                    sim_time_s=sim_t,
                    step=frame.step,
                    pose=pose,
                    details={"clearance_m": fog_clr},
                )
        elif 0.0 <= fog_clr < 0.025 and (sim_t - self._last_near_miss_t) >= 1.0:
            self._last_near_miss_t = sim_t
            self.fog_near_misses += 1
            self._emit(
                "FOG_OBSTACLE_NEAR_MISS",
                "warning",
                f"雾区障碍擦边通过（最小间隙 {fog_clr*1000:.1f} mm）",
                sim_time_s=sim_t,
                step=frame.step,
                pose=pose,
                details={"clearance_m": fog_clr},
            )
        self._prev_fog_hit = bool(frame.obstacle_hit)

        # 4. Static sign / gate post collisions
        post_hit, post_clr, hit_post_id = self.evaluate_static_posts(vehicle)
        if post_clr < self.min_post_clearance_m:
            self.min_post_clearance_m = post_clr
        if post_hit:
            self.post_contact_time_s += dt
            if not self._prev_post_hit:
                self.post_hits += 1
                if hit_post_id and hit_post_id not in self.hit_post_ids:
                    self.hit_post_ids.append(hit_post_id)
                sev_post: EventSeverity = "critical" if self.profile == "strict" else "violation"
                self._emit(
                    "POST_COLLISION",
                    sev_post,
                    f"碰撞赛道立柱/标志牌（{hit_post_id or 'post'}，间隙 {post_clr*1000:.0f} mm）",
                    sim_time_s=sim_t,
                    step=frame.step,
                    pose=pose,
                    details={"post_id": hit_post_id, "clearance_m": post_clr},
                )
        self._prev_post_hit = post_hit

        # 5. Track keeping & arena bounds
        if not frame.in_bounds:
            self.arena_oob_time_s += dt
            if self._prev_in_bounds:
                self.arena_oob_events += 1
                self._emit(
                    "ARENA_OOB",
                    "critical",
                    "车身包络超出 3.20×2.40m 赛道内边界",
                    sim_time_s=sim_t,
                    step=frame.step,
                    pose=pose,
                )
        self._prev_in_bounds = bool(frame.in_bounds)

        wheels_off, max_exc, centroid_off = self.evaluate_track_keeping(vehicle)
        if max_exc > self.max_excursion_m:
            self.max_excursion_m = max_exc
        if wheels_off > 0:
            self.wheel_off_road_time_s += dt
        if centroid_off:
            self.off_road_time_s += dt
            if not self._prev_centroid_off:
                self.off_road_events += 1
                self._emit(
                    "OFF_ROAD_EXCURSION",
                    "warning",
                    f"车辆中心偏离白色赛道（偏出 {max_exc*1000:.0f} mm）",
                    sim_time_s=sim_t,
                    step=frame.step,
                    pose=pose,
                    details={"excursion_m": max_exc, "wheels_off": wheels_off},
                )
            if self.profile == "strict" and self.off_road_time_s > 0.15 and not self._strict_offroad_violated:
                self._strict_offroad_violated = True
                self._emit(
                    "OFF_ROAD_VIOLATION",
                    "violation",
                    f"严格模式：累计偏离赛道 {self.off_road_time_s:.2f}s (>0.15s)",
                    sim_time_s=sim_t,
                    step=frame.step,
                    pose=pose,
                )
        self._prev_centroid_off = centroid_off

        # 6. Mirror FRS-1 TaskLedger updates
        self._mirror_task(task_current, sim_time_s=sim_t, step=frame.step, pose=pose)
        expected_bay = self.parking["expected_bay"]
        expected_mode = self.parking["expected_park_mode"]

        # 7. Exact parking OBB & heading precision
        self.parking["dwell_status"] = str(frame.dwell_status)
        self.parking["obb_2d"] = [[round(px, 4), round(py, 4)] for px, py in obb]
        parked_hit = self._find_parked_bay(float(frame.x_m), float(frame.y_m), obb)
        if parked_hit is not None:
            bay, metrics = parked_hit
            h_metrics = bay_heading_metrics(float(frame.yaw_rad), -0.5 * math.pi)
            bay_label = str(bay["label"])
            bay_correct = bay_label == str(expected_bay)
            mode_ok = (expected_mode is None) or (h_metrics["actual_park_mode"] == expected_mode)
            self.parking.update(
                {
                    "bay_label": bay_label,
                    "bay_correct": bay_correct,
                    "actual_park_mode": h_metrics["actual_park_mode"],
                    "park_mode_ok": mode_ok,
                    "obb_inside_pct": round(metrics["inside_ratio"] * 100.0, 1),
                    "all_corners_in_bay": bool(metrics["all_corners_inside"]),
                    "max_protrusion_mm": round(metrics["max_protrusion_m"] * 1000.0, 1),
                    "center_offset_x_mm": round(metrics["center_offset_x_m"] * 1000.0, 1),
                    "center_offset_y_mm": round(metrics["center_offset_y_m"] * 1000.0, 1),
                    "heading_error_deg": round(h_metrics["heading_error_deg"], 1),
                    "bay_rect": [float(bay["x0_m"]), float(bay["y0_m"]), float(bay["x1_m"]), float(bay["y1_m"])],
                }
            )
            if frame.dwell_status == "completed" and not self._park_event_emitted:
                self._park_event_emitted = True
                self.run_completed = True
                if not bay_correct:
                    self._emit(
                        "WRONG_BAY_PARK",
                        "violation",
                        f"停入 {bay_label} 号车位（要求 {expected_bay} 号位）",
                        sim_time_s=sim_t,
                        step=frame.step,
                        pose=pose,
                    )
                elif not mode_ok:
                    self._emit(
                        "PARK_MODE_MISMATCH",
                        "violation",
                        f"入库方向不符：实际 {h_metrics['actual_park_mode']}（要求 {expected_mode}）",
                        sim_time_s=sim_t,
                        step=frame.step,
                        pose=pose,
                    )
                elif not metrics["all_corners_inside"]:
                    self._emit(
                        "PARK_PROTRUSION_WARNING",
                        "violation" if self.profile == "strict" else "warning",
                        f"车体探出车位框 {metrics['max_protrusion_m']*1000:.1f} mm（覆盖 {metrics['inside_ratio']*100:.1f}%）",
                        sim_time_s=sim_t,
                        step=frame.step,
                        pose=pose,
                    )
                else:
                    self._emit(
                        "PARK_VERIFIED",
                        "info",
                        f"精准停入 {bay_label} 号位（{h_metrics['actual_park_mode']} · 覆盖 {metrics['inside_ratio']*100:.1f}% · 偏角 {h_metrics['heading_error_deg']:.1f}°）",
                        sim_time_s=sim_t,
                        step=frame.step,
                        pose=pose,
                    )
        if self.task_done:
            self.run_completed = True

        self._recompute_verdict()

    def _recompute_verdict(self) -> None:
        items: list[dict[str, str]] = []

        # 1. Vehicle spec
        items.append(
            {
                "id": "vehicle_spec",
                "label": "30×30×15 cm 尺寸合规",
                "status": "pass" if self.vehicle_spec_ok else "fail",
                "detail": f"{self.vehicle_params.length_m*100:.1f}×{self.vehicle_params.width_m*100:.1f}×{self.vehicle_params.height_m*100:.1f} cm",
            }
        )

        # 2. Pedestrian yield
        if self.pedestrian_status == "collision":
            p_st, p_dt = "fail", f"碰撞 {self.pedestrian_hits} 次"
        elif self.pedestrian_status == "failed_yield":
            p_st, p_dt = "fail", "未停车礼让"
        elif self.pedestrian_status == "yielded_clean":
            p_st, p_dt = "pass", "已礼让通过"
        else:
            p_st, p_dt = "pending", "待触发" if self.pedestrian_status == "waiting" else "横穿中"
        items.append({"id": "pedestrian_yield", "label": "斑马线礼让行人", "status": p_st, "detail": p_dt})

        # 3. Fog obstacle avoidance
        if self.fog_hits > 0:
            f_st, f_dt = "fail", f"碰撞 {self.fog_hits} 次"
        elif self.fog_near_misses > 0:
            f_st, f_dt = "warn", f"擦边 {self.fog_near_misses} 次 · 最小 {self.min_fog_clearance_m*1000:.0f}mm"
        elif self.sector_times[3] is not None:
            clr_txt = f"{self.min_fog_clearance_m*1000:.0f}mm" if self.min_fog_clearance_m < 5.0 else "--"
            f_st, f_dt = "pass", f"零碰撞 · 最小 {clr_txt}"
        else:
            f_st, f_dt = "pending", "未完成雾区"
        items.append({"id": "fog_avoidance", "label": "雾区动态障碍零碰撞", "status": f_st, "detail": f_dt})

        # 4. Static post clearance
        if self.post_hits > 0:
            st_st, st_dt = "fail", f"碰撞 {self.post_hits} 次"
        elif self.min_post_clearance_m < 5.0:
            st_st, st_dt = "pass", f"最小 {self.min_post_clearance_m*1000:.0f}mm"
        else:
            st_st, st_dt = "pending", "检测中"
        items.append({"id": "post_clearance", "label": "标志牌/雾门柱零碰撞", "status": st_st, "detail": st_dt})

        # 5. Track keeping
        if self.arena_oob_events > 0:
            t_st, t_dt = "fail", f"越出场地 {self.arena_oob_events} 次"
        elif self._strict_offroad_violated:
            t_st, t_dt = "fail", f"偏出 {self.off_road_time_s:.2f}s"
        elif self.off_road_events > 0:
            t_st, t_dt = "warn", f"中心离道 {self.off_road_events} 次 / {self.off_road_time_s:.2f}s"
        elif self.wheel_off_road_time_s > 0.0:
            t_st, t_dt = "pass", f"轻微压边 {self.max_excursion_m*1000:.0f}mm"
        else:
            t_st, t_dt = "pass", "全程道内"
        items.append({"id": "track_keeping", "label": "赛道边界与道内保持", "status": t_st, "detail": t_dt})

        # 6. Sector order
        visited = sum(1 for t in self.sector_times if t is not None)
        if self.skipped_sectors:
            s_st = "fail" if self.profile == "strict" else "warn"
            s_dt = f"跳区 {len(self.skipped_sectors)} · {visited}/8"
        elif visited == len(SECTOR_DEFS):
            s_st, s_dt = "pass", "8/8 完整"
        else:
            s_st, s_dt = "pending", f"{visited}/8{' (传送)' if self.partial_run else ''}"
        items.append({"id": "sector_order", "label": "8 扇区顺序完整", "status": s_st, "detail": s_dt})

        # 7. Task sequence / target bay
        if self.parking["task_applicable"]:
            if self.task_violations:
                tk_st, tk_dt = "fail", self.task_violations[0]
            elif self.task_done:
                tk_st, tk_dt = "pass", "账本已达成"
            else:
                tk_st, tk_dt = "pending", "执行中"
        else:
            if self.parking["bay_label"] is not None:
                if self.parking["bay_correct"]:
                    tk_st, tk_dt = "pass", f"目标 {self.parking['bay_label']} 号位"
                else:
                    tk_st, tk_dt = "fail", f"错停 {self.parking['bay_label']}（要求 {self.parking['expected_bay']}）"
            else:
                tk_st, tk_dt = "pending", f"目标 {self.parking['expected_bay']} 号位"
        items.append({"id": "task_sequence", "label": "FRS-1 时序/目标车位", "status": tk_st, "detail": tk_dt})

        # 8. Parking precision
        if self.parking["bay_label"] is not None and self.parking["dwell_status"] in ("counting", "completed"):
            if self.parking["park_mode_ok"] is False:
                pk_st = "fail"
                pk_dt = f"方向不符({self.parking['actual_park_mode']})"
            elif self.parking["all_corners_in_bay"]:
                pk_st = "pass"
                pk_dt = f"覆盖 {self.parking['obb_inside_pct']:.1f}% · 偏角 {self.parking['heading_error_deg']:.1f}°"
            elif self.parking["obb_inside_pct"] >= 85.0:
                pk_st = "fail" if self.profile == "strict" else "warn"
                pk_dt = f"探出 {self.parking['max_protrusion_mm']:.0f}mm · 覆盖 {self.parking['obb_inside_pct']:.1f}%"
            else:
                pk_st = "fail"
                pk_dt = f"覆盖过低 {self.parking['obb_inside_pct']:.1f}%"
        else:
            pk_st, pk_dt = "pending", "待入库"
        items.append({"id": "parking_precision", "label": "入库方向与在框精度", "status": pk_st, "detail": pk_dt})

        self.checklist = items
        self.violation_count = sum(1 for e in self.events if e.severity in ("violation", "critical"))
        self.warning_count = sum(1 for e in self.events if e.severity == "warning")

        if any(i["status"] == "fail" for i in items):
            self.verdict = "failed"
        elif self.run_completed:
            self.verdict = "passed_with_warnings" if any(i["status"] == "warn" for i in items) else "passed"
        else:
            self.verdict = "running"

    def report(self) -> dict[str, Any]:
        sectors = [
            {
                "code": code,
                "label": label,
                "entered_at_s": self.sector_times[i],
                "split_s": self.sector_splits[i],
                "visited": self.sector_times[i] is not None,
                "skipped": code in self.skipped_sectors,
            }
            for i, (code, label) in enumerate(SECTOR_DEFS)
        ]
        return {
            "profile": self.profile,
            "agent_id": self.agent_id,
            "target_bay": self.target_bay,
            "spawn_id": self.spawn_id,
            "partial_run": self.partial_run,
            "verdict": self.verdict,
            "violation_count": self.violation_count,
            "warning_count": self.warning_count,
            "sim_time_s": round(self._last_sim_t, 3),
            "wall_time_s": round(max(0.0, time.monotonic() - self._wall_t0), 3),
            "vehicle_spec_ok": self.vehicle_spec_ok,
            "sectors_visited": sum(1 for t in self.sector_times if t is not None),
            "sectors_total": len(SECTOR_DEFS),
            "sectors": sectors,
            "pedestrian": {
                "status": self.pedestrian_status,
                "hits": self.pedestrian_hits,
                "stopped_before_crosswalk": self._ped_stopped_before_cw,
            },
            "collisions": {
                "fog_hits": self.fog_hits,
                "fog_near_misses": self.fog_near_misses,
                "fog_contact_time_s": round(self.fog_contact_time_s, 3),
                "min_fog_clearance_m": round(self.min_fog_clearance_m, 4),
                "post_hits": self.post_hits,
                "post_contact_time_s": round(self.post_contact_time_s, 3),
                "min_post_clearance_m": round(self.min_post_clearance_m, 4),
                "hit_post_ids": list(self.hit_post_ids),
            },
            "track": {
                "arena_oob_events": self.arena_oob_events,
                "arena_oob_time_s": round(self.arena_oob_time_s, 3),
                "off_road_events": self.off_road_events,
                "off_road_time_s": round(self.off_road_time_s, 3),
                "wheel_off_road_time_s": round(self.wheel_off_road_time_s, 3),
                "max_excursion_m": round(self.max_excursion_m, 4),
            },
            "parking": dict(self.parking),
            "checklist": list(self.checklist),
            "events": [asdict(ev) for ev in self.events],
        }

    def export_json(self, out_dir: Path) -> Path:
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = out_dir / f"referee_{self.agent_id}_{ts}.json"
        path.write_text(json.dumps(self.report(), ensure_ascii=False, indent=2), encoding="utf-8")
        return path
