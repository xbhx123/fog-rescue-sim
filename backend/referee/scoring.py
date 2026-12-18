"""Pluggable scorer interface: 22nd returns official_score=None; 21st provides
historical February / V3.0 regression and June site state machine.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any

from backend.schema.models import FactualEvent


class BaseScorer(ABC):
    @abstractmethod
    def official_score(self, events: list[FactualEvent]) -> float | None:
        """Return official score if rules are published, else None."""


class FogRescue22Scorer(BaseScorer):
    """22nd Fog Rescue official scoring is unreleased; returns None."""

    def official_score(self, events: list[FactualEvent]) -> float | None:
        return None

    @staticmethod
    def training_metrics(
        events: list[FactualEvent],
        min_cylinder_clearance_m: float,
        referee_time_s: float,
        display_time_s: float,
        whiteout_frame_count: int,
    ) -> dict[str, Any]:
        return {
            "official_score": None,
            "duration_referee_s": round(referee_time_s, 3),
            "duration_display_s": round(display_time_s, 3),
            "min_cylinder_clearance_m": round(min_cylinder_clearance_m, 4),
            "cylinder_collision_count": sum(1 for e in events if e.event_type == "cylinder_collision"),
            "boundary_touch_count": sum(1 for e in events if e.event_type == "boundary_touch"),
            "terrain_traverse_count": sum(1 for e in events if e.event_type == "terrain_enter"),
            "pedestrian_conflict_count": sum(1 for e in events if e.event_type == "pedestrian_conflict"),
            "whiteout_frame_count": whiteout_frame_count,
        }


class Model21HistoricalScorer(BaseScorer):
    """21st Model group historical checker (Feb manual -5s coin, V3.0 -3s coin)."""

    def __init__(
        self,
        min_gates_per_lap: int = 5,
        collision_penalty_s: float = 20.0,
        wrong_branch_penalty_s: float = 30.0,
        traffic_rule_penalty_s: float = 40.0,
        coin_bonus_s: float = -5.0,
        max_run_s: float = 600.0,
    ) -> None:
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
        was = obstacle_id in self.active_collisions
        if overlapping and not was:
            self.active_collisions.add(obstacle_id)
            self.collision_count += 1
            return True
        if not overlapping and was:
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

    def official_score(self, events: list[FactualEvent]) -> float | None:
        return self.net_time_s()


class MatchStateMachine21June:
    """21st June site handbook V1 state machine (PREP <= 60s, 720s session, 3 attempts)."""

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
            self.state = "READY"

    def enter_arena(self) -> None:
        if self.state == "PREP":
            self.state = "READY"

    def start_run(self, official: bool) -> None:
        if self.state not in ("READY", "RESET"):
            raise RuntimeError(f"Cannot start from {self.state}")
        if self.session_clock_s >= self.session_limit_s:
            self.state = "FINISHED"
            raise RuntimeError("Session exhausted")
        if official and self.official_attempts_used >= self.max_official_attempts:
            raise RuntimeError("No official attempts remaining")
        self.attempt_clock_s = 0.0
        self.lap_clock_s = 0.0
        self.state = "OFFICIAL_RUN" if official else "DEBUG_RUN"

    def tick_run(self, dt: float) -> None:
        if self.state not in ("DEBUG_RUN", "OFFICIAL_RUN"):
            raise RuntimeError(f"Not running: {self.state}")
        step = min(dt, max(0.0, self.session_limit_s - self.session_clock_s))
        self.session_clock_s += step
        self.attempt_clock_s += step
        self.lap_clock_s += step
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
                self.invalid_reasons.append(reason)
        self.state = "RESET" if self.session_clock_s < self.session_limit_s else "FINISHED"

    def complete_reset(self) -> None:
        if self.state == "RESET":
            self.state = "READY" if self.session_clock_s < self.session_limit_s else "FINISHED"
