#!/usr/bin/env python3
"""Pure Python standard-library deterministic simulation core for 22nd Fog Rescue
and 21st Model group historical referee / state-machine regression.
"""

from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Any


def wrap_angle(angle: float) -> float:
    """Wrap angle to (-pi, pi]."""
    a = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if a == -math.pi else a


@dataclass
class VehicleParams:
    length_m: float = 0.28
    width_m: float = 0.22
    wheelbase_m: float = 0.18
    front_overhang_m: float = 0.05
    rear_overhang_m: float = 0.05
    max_steer_deg: float = 32.0
    max_steer_rate_deg_s: float = 180.0
    max_speed_mps: float = 1.20
    max_accel_mps2: float = 2.00


@dataclass
class AckermannVehicle:
    """Kinematic bicycle Ackermann vehicle referenced at the rear axle midpoint."""

    x: float
    y: float
    yaw: float
    v: float = 0.0
    steer: float = 0.0
    params: VehicleParams = field(default_factory=VehicleParams)

    def step(self, target_v: float, target_steer: float, dt: float) -> None:
        max_steer = math.radians(self.params.max_steer_deg)
        clamped_steer = max(-max_steer, min(max_steer, target_steer))
        max_dsteer = math.radians(self.params.max_steer_rate_deg_s) * dt
        dsteer = max(-max_dsteer, min(max_dsteer, clamped_steer - self.steer))
        self.steer += dsteer

        clamped_v = max(0.0, min(self.params.max_speed_mps, target_v))
        max_dv = self.params.max_accel_mps2 * dt
        dv = max(-max_dv, min(max_dv, clamped_v - self.v))
        self.v += dv

        # Midpoint integration for kinematic bicycle model
        yaw_rate = (self.v / self.params.wheelbase_m) * math.tan(self.steer)
        yaw_mid = self.yaw + 0.5 * yaw_rate * dt
        self.x += self.v * math.cos(yaw_mid) * dt
        self.y += self.v * math.sin(yaw_mid) * dt
        self.yaw = wrap_angle(self.yaw + yaw_rate * dt)

    def obb_corners(self) -> list[tuple[float, float]]:
        """Return 4 world-frame corners of the vehicle bounding box (FL, RL, RR, FR)."""
        x_f = self.params.wheelbase_m + self.params.front_overhang_m
        x_r = -self.params.rear_overhang_m
        hw = 0.5 * self.params.width_m
        local_pts = [(x_f, hw), (x_r, hw), (x_r, -hw), (x_f, -hw)]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + lx * c - ly * s, self.y + lx * s + ly * c) for lx, ly in local_pts]

    def clearance_to_circle(self, cx: float, cy: float, radius: float) -> float:
        """Signed clearance from vehicle OBB to a circle (<= 0 means collision)."""
        dx = cx - self.x
        dy = cy - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c

        x_min = -self.params.rear_overhang_m
        x_max = self.params.wheelbase_m + self.params.front_overhang_m
        hw = 0.5 * self.params.width_m
        clamped_x = max(x_min, min(x_max, lx))
        clamped_y = max(-hw, min(hw, ly))
        dist = math.hypot(lx - clamped_x, ly - clamped_y)
        return dist - radius

    def within_bounds(self, width_m: float, height_m: float) -> bool:
        """Check if all 4 OBB corners stay inside [0, width_m] x [0, height_m]."""
        for px, py in self.obb_corners():
            if px < 0.0 or px > width_m or py < 0.0 or py > height_m:
                return False
        return True


@dataclass
class RangeBeamReading:
    angle_local_rad: float
    distance_m: float
    hit: bool
    hit_id: str | None
    hit_point: tuple[float, float]


class RangeSensorArray:
    """Front-mounted ToF / range sensor array unaffected by optical fog."""

    def __init__(
        self,
        mount_offset_x_m: float = 0.22,
        mount_offset_y_m: float = 0.0,
        fov_deg: float = 56.0,
        num_beams: int = 15,
        min_range_m: float = 0.03,
        max_range_m: float = 1.60,
        noise_std_m: float = 0.004,
        seed: int = 42,
    ) -> None:
        self.mount_offset_x_m = mount_offset_x_m
        self.mount_offset_y_m = mount_offset_y_m
        self.fov_rad = math.radians(fov_deg)
        self.num_beams = num_beams
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.noise_std_m = noise_std_m
        self._rng = random.Random(seed)

    def scan(
        self,
        vehicle: AckermannVehicle,
        obstacles: list[dict[str, Any]],
    ) -> tuple[tuple[float, float], list[RangeBeamReading]]:
        c, s = math.cos(vehicle.yaw), math.sin(vehicle.yaw)
        ox = vehicle.x + self.mount_offset_x_m * c - self.mount_offset_y_m * s
        oy = vehicle.y + self.mount_offset_x_m * s + self.mount_offset_y_m * c

        readings: list[RangeBeamReading] = []
        if self.num_beams == 1:
            local_angles = [0.0]
        else:
            half = 0.5 * self.fov_rad
            step = self.fov_rad / (self.num_beams - 1)
            local_angles = [-half + i * step for i in range(self.num_beams)]

        for ang in local_angles:
            world_ang = vehicle.yaw + ang
            dx = math.cos(world_ang)
            dy = math.sin(world_ang)
            best_t = self.max_range_m
            best_id: str | None = None

            for obs in obstacles:
                if not obs.get("range_detectable", True):
                    continue
                if obs.get("kind") != "cylinder":
                    continue
                cx = float(obs["x_m"])
                cy = float(obs["y_m"])
                r = float(obs["radius_m"])
                # Ray (ox, oy) + t*(dx, dy) vs circle (cx, cy, r)
                fx = ox - cx
                fy = oy - cy
                b = 2.0 * (fx * dx + fy * dy)
                c_term = fx * fx + fy * fy - r * r
                disc = b * b - 4.0 * c_term
                if disc < 0.0:
                    continue
                sqrt_d = math.sqrt(disc)
                t1 = 0.5 * (-b - sqrt_d)
                t2 = 0.5 * (-b + sqrt_d)
                for t in (t1, t2):
                    if self.min_range_m <= t < best_t:
                        best_t = t
                        best_id = str(obs["id"])

            hit = best_id is not None
            measured = best_t
            if hit and self.noise_std_m > 0.0:
                measured = max(
                    self.min_range_m,
                    min(self.max_range_m, best_t + self._rng.gauss(0.0, self.noise_std_m)),
                )
            hx = ox + best_t * dx
            hy = oy + best_t * dy
            readings.append(
                RangeBeamReading(
                    angle_local_rad=ang,
                    distance_m=measured,
                    hit=hit,
                    hit_id=best_id,
                    hit_point=(hx, hy),
                )
            )
        return (ox, oy), readings


class FogField:
    """Evaluates progressive fog opacity affecting onboard vision only."""

    def __init__(self, fog_zones: list[dict[str, Any]]) -> None:
        self.fog_zones = fog_zones

    @staticmethod
    def _smoothstep(t: float) -> float:
        t = max(0.0, min(1.0, t))
        return t * t * (3.0 - 2.0 * t)

    def evaluate(self, x: float, y: float) -> tuple[float, float, str | None]:
        """Return (fog_alpha, visual_confidence, active_zone_id)."""
        best_alpha = 0.0
        best_id: str | None = None
        for z in self.fog_zones:
            ox0, oy0, ox1, oy1 = z["outer_rect_m"]
            cx0, cy0, cx1, cy1 = z["core_rect_m"]
            max_a = float(z.get("max_fog_alpha", 0.98))
            if not (ox0 <= x <= ox1 and oy0 <= y <= oy1):
                continue

            if x < cx0:
                tx = (x - ox0) / max(1e-6, cx0 - ox0)
            elif x > cx1:
                tx = (ox1 - x) / max(1e-6, ox1 - cx1)
            else:
                tx = 1.0

            if y < cy0:
                ty = (y - oy0) / max(1e-6, cy0 - oy0)
            elif y > cy1:
                ty = (oy1 - y) / max(1e-6, oy1 - cy1)
            else:
                ty = 1.0

            alpha = max_a * self._smoothstep(min(tx, ty))
            if alpha > best_alpha:
                best_alpha = alpha
                best_id = str(z["id"])

        visual_conf = max(0.0, 1.0 - best_alpha)
        return best_alpha, visual_conf, best_id


class DisplayDelayBuffer:
    """Simulates display/capture pipeline delay between referee clock and screen clock."""

    def __init__(self, delay_s: float = 0.08) -> None:
        self.delay_s = max(0.0, delay_s)
        self._queue: deque[dict[str, Any]] = deque()

    def push_and_sample(self, referee_time_s: float, snapshot: dict[str, Any]) -> dict[str, Any]:
        self._queue.append({"referee_time_s": referee_time_s, "snapshot": snapshot})
        target_t = referee_time_s - self.delay_s + 1e-9
        chosen = self._queue[0]
        while len(self._queue) > 1 and self._queue[1]["referee_time_s"] <= target_t:
            self._queue.popleft()
            chosen = self._queue[0]
        out = dict(chosen["snapshot"])
        out["display_time_s"] = round(chosen["referee_time_s"], 4)
        return out


@dataclass
class FactualEvent:
    event_type: str
    referee_time_s: float
    display_time_s: float
    detail: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "event_type": self.event_type,
            "referee_time_s": round(self.referee_time_s, 4),
            "display_time_s": round(self.display_time_s, 4),
            "detail": self.detail,
        }


class EventLogger22:
    """Logs factual events with dual clocks for 22nd Fog Rescue.

    Official scoring function explicitly returns None until rules are finalized.
    """

    def __init__(self) -> None:
        self.events: list[FactualEvent] = []
        self._active_states: dict[str, bool] = {}

    def record(
        self,
        event_type: str,
        referee_time_s: float,
        display_time_s: float,
        detail: dict[str, Any] | None = None,
    ) -> None:
        self.events.append(
            FactualEvent(
                event_type=event_type,
                referee_time_s=referee_time_s,
                display_time_s=display_time_s,
                detail=detail or {},
            )
        )

    def update_edge_state(
        self,
        key: str,
        is_active: bool,
        enter_event: str,
        exit_event: str | None,
        referee_time_s: float,
        display_time_s: float,
        detail: dict[str, Any] | None = None,
    ) -> None:
        prev = self._active_states.get(key, False)
        if not prev and is_active:
            self.record(enter_event, referee_time_s, display_time_s, detail)
        elif prev and not is_active and exit_event:
            self.record(exit_event, referee_time_s, display_time_s, detail)
        self._active_states[key] = is_active

    @staticmethod
    def official_score() -> None:
        """22nd Fog Rescue official penalties/scoring are not yet released."""
        return None

    def training_metrics(self, frames: list[dict[str, Any]]) -> dict[str, Any]:
        min_cyl = min((f["min_cylinder_clearance_m"] for f in frames), default=float("inf"))
        max_lat = max((abs(f["cross_track_error_m"]) for f in frames), default=0.0)
        collisions = sum(1 for e in self.events if e.event_type == "cylinder_collision")
        boundary_touches = sum(1 for e in self.events if e.event_type == "boundary_touch")
        terrain_entries = sum(1 for e in self.events if e.event_type == "terrain_enter")
        whiteout_frames = sum(1 for f in frames if f["fog_alpha"] >= 0.95)
        return {
            "official_score": self.official_score(),
            "duration_referee_s": round(frames[-1]["referee_time_s"], 3) if frames else 0.0,
            "duration_display_s": round(frames[-1]["display_time_s"], 3) if frames else 0.0,
            "min_cylinder_clearance_m": round(min_cyl, 4),
            "max_cross_track_error_m": round(max_lat, 4),
            "cylinder_collision_count": collisions,
            "boundary_touch_count": boundary_touches,
            "terrain_traverse_count": terrain_entries,
            "whiteout_frame_count": whiteout_frames,
        }


class Referee21Feb:
    """21st Model group Feb manual checker (historical baseline only, never 22nd)."""

    def __init__(
        self,
        total_gates: int = 6,
        min_gates_per_lap: int = 5,
        collision_penalty_s: float = 20.0,
        wrong_branch_penalty_s: float = 30.0,
        traffic_rule_penalty_s: float = 40.0,
        coin_bonus_s: float = -5.0,
        max_run_s: float = 600.0,
    ) -> None:
        self.total_gates = total_gates
        self.min_gates_per_lap = min_gates_per_lap
        self.collision_penalty_s = collision_penalty_s
        self.wrong_branch_penalty_s = wrong_branch_penalty_s
        self.traffic_rule_penalty_s = traffic_rule_penalty_s
        self.coin_bonus_s = coin_bonus_s
        self.max_run_s = max_run_s

        self.reset()

    def reset(self) -> None:
        self.elapsed_s = 0.0
        self.laps_completed = 0
        self.current_lap_gates: set[str] = set()
        self.collected_coins: set[str] = set()
        self.active_collisions: set[str] = set()
        self.collision_count = 0
        self.wrong_branch_count = 0
        self.traffic_violation_count = 0
        self.coin_count = 0
        self.timed_out = False

    def step_time(self, dt: float) -> None:
        self.elapsed_s += dt
        if self.elapsed_s >= self.max_run_s:
            self.timed_out = True

    def update_collision(self, obstacle_id: str, overlapping: bool) -> bool:
        """Deduplicate continuous overlap into a single collision penalty."""
        was_overlapping = obstacle_id in self.active_collisions
        if overlapping and not was_overlapping:
            self.active_collisions.add(obstacle_id)
            self.collision_count += 1
            return True
        if not overlapping and was_overlapping:
            self.active_collisions.discard(obstacle_id)
        return False

    def pass_hidden_gate(self, gate_id: str) -> None:
        self.current_lap_gates.add(gate_id)

    def pass_arch(self) -> bool:
        if len(self.current_lap_gates) >= self.min_gates_per_lap:
            self.laps_completed += 1
            self.current_lap_gates.clear()
            return True
        return False

    def record_wrong_branch(self) -> None:
        self.wrong_branch_count += 1

    def record_traffic_violation(self) -> None:
        self.traffic_violation_count += 1

    def collect_coin(self, coin_id: str) -> bool:
        """Coins deactivate permanently after first collection."""
        if coin_id in self.collected_coins:
            return False
        self.collected_coins.add(coin_id)
        self.coin_count += 1
        return True

    def net_time_s(self) -> float:
        return (
            self.elapsed_s
            + self.collision_count * self.collision_penalty_s
            + self.wrong_branch_count * self.wrong_branch_penalty_s
            + self.traffic_violation_count * self.traffic_rule_penalty_s
            + self.coin_count * self.coin_bonus_s
        )

    def rank_key(self) -> tuple[int, float]:
        """Higher laps first, then lower net_time_s; 0 laps is unranked."""
        if self.laps_completed <= 0:
            return (0, float("inf"))
        return (self.laps_completed, self.net_time_s())

    @staticmethod
    def rank_entries(entries: list[dict[str, Any]]) -> list[dict[str, Any]]:
        ranked = [e for e in entries if e["laps_completed"] > 0]
        ranked.sort(key=lambda e: (-e["laps_completed"], e["net_time_s"]))
        return ranked


class MatchStateMachine21June:
    """21st June site handbook V1 match state machine (PREP / 12-min session / 3 attempts)."""

    def __init__(
        self,
        prep_limit_s: float = 60.0,
        session_limit_s: float = 720.0,
        max_official_attempts: int = 3,
    ) -> None:
        self.prep_limit_s = prep_limit_s
        self.session_limit_s = session_limit_s
        self.max_official_attempts = max_official_attempts

        self.state = "PREP"
        self.prep_clock_s = 0.0
        self.session_clock_s = 0.0
        self.attempt_clock_s = 0.0
        self.lap_clock_s = 0.0
        self.official_attempts_used = 0
        self.valid_scores: list[float] = []
        self.invalid_reasons: list[str] = []

    def advance_prep(self, dt: float) -> None:
        if self.state != "PREP":
            raise RuntimeError("Not in PREP state")
        self.prep_clock_s += dt
        if self.prep_clock_s >= self.prep_limit_s:
            self.enter_arena()

    def enter_arena(self) -> None:
        if self.state == "PREP":
            self.state = "READY"

    def start_run(self, official: bool) -> None:
        if self.state not in ("READY", "RESET"):
            raise RuntimeError(f"Cannot start run from {self.state}")
        if self.session_clock_s >= self.session_limit_s:
            self.state = "FINISHED"
            raise RuntimeError("Session time exhausted")
        if official and self.official_attempts_used >= self.max_official_attempts:
            raise RuntimeError("No official attempts left")
        self.attempt_clock_s = 0.0
        self.lap_clock_s = 0.0
        self.state = "OFFICIAL_RUN" if official else "DEBUG_RUN"

    def tick_run(self, dt: float, lap_reset: bool = False) -> None:
        if self.state not in ("DEBUG_RUN", "OFFICIAL_RUN"):
            raise RuntimeError(f"Not running: {self.state}")
        remaining = max(0.0, self.session_limit_s - self.session_clock_s)
        step = min(dt, remaining)
        self.session_clock_s += step
        self.attempt_clock_s += step
        self.lap_clock_s = 0.0 if lap_reset else self.lap_clock_s + step
        if self.session_clock_s >= self.session_limit_s:
            if self.state == "OFFICIAL_RUN":
                self.invalid_reasons.append("session_timeout")
            self.state = "FINISHED"

    def finish_run(self, valid_finish: bool, score_s: float | None = None, reason: str = "incomplete") -> None:
        if self.state not in ("DEBUG_RUN", "OFFICIAL_RUN"):
            return
        if self.state == "OFFICIAL_RUN":
            if valid_finish:
                self.official_attempts_used += 1
                self.valid_scores.append(score_s if score_s is not None else self.attempt_clock_s)
            else:
                # Incomplete / touched debug does not consume an official attempt slot
                self.invalid_reasons.append(reason)
        self.state = "RESET" if self.session_clock_s < self.session_limit_s else "FINISHED"

    def complete_reset(self) -> None:
        if self.state == "RESET":
            self.state = "READY" if self.session_clock_s < self.session_limit_s else "FINISHED"

    def best_score(self) -> float | None:
        return min(self.valid_scores) if self.valid_scores else None
