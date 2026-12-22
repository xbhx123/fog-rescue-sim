"""Multi-board QR timing manager with per-board fixed / timeline / round-robin schedules."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

from backend.tasks.models import (
    PRESETS,
    SIDE_STOP_DURATION,
    TaskPlan,
    TaskService,
    TaskStep,
    describe_plan,
    payload_bytes,
    plan_to_matrix,
    validate_task_plan,
)

ScheduleMode = Literal["fixed", "timeline", "round_robin"]
SCHEDULE_MODES: tuple[str, ...] = ("fixed", "timeline", "round_robin")
MAX_QR_BOARDS = 4
MAX_BOARD_ENTRIES = 8

DEFAULT_BOARD_SLOTS: tuple[dict[str, Any], ...] = (
    {
        "id": "qr_bottom",
        "name": "底直道提示牌",
        "x_m": 0.88,
        "y_m": 0.04,
        "yaw_rad": 0.7854,
        "hint": "主牌 · 底直道",
    },
    {
        "id": "qr_start",
        "name": "出发区后提示牌",
        "x_m": 0.44,
        "y_m": 1.56,
        "yaw_rad": 0.0,
        "hint": "左直道斑马线后",
    },
    {
        "id": "qr_east",
        "name": "右直道提示牌",
        "x_m": 2.76,
        "y_m": 1.48,
        "yaw_rad": -1.5708,
        "hint": "出雾右转后",
    },
    {
        "id": "qr_inner",
        "name": "内支路提示牌",
        "x_m": 1.58,
        "y_m": 0.44,
        "yaw_rad": 0.0,
        "hint": "内下支路分岔旁",
    },
)


@dataclass
class QrScheduleEntry:
    label: str
    plan: TaskPlan
    duration_s: float = 8.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "label": self.label,
            "duration_s": round(float(self.duration_s), 2),
            "plan": self.plan.to_dict(),
        }


@dataclass
class QrBoardConfig:
    id: str
    name: str
    enabled: bool
    primary: bool
    x_m: float
    y_m: float
    yaw_rad: float
    schedule_mode: ScheduleMode = "fixed"
    loop_timeline: bool = True
    entries: list[QrScheduleEntry] = field(default_factory=list)
    active_index: int = 0

    def active_entry(self) -> QrScheduleEntry:
        idx = max(0, min(self.active_index, len(self.entries) - 1))
        return self.entries[idx]

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "enabled": self.enabled,
            "primary": self.primary,
            "x_m": round(float(self.x_m), 4),
            "y_m": round(float(self.y_m), 4),
            "yaw_rad": round(float(self.yaw_rad), 4),
            "schedule_mode": self.schedule_mode,
            "loop_timeline": self.loop_timeline,
            "entries": [e.to_dict() for e in self.entries],
            "active_index": self.active_index,
        }


def _copy_plan(plan: TaskPlan) -> TaskPlan:
    return TaskPlan(
        board_id=plan.board_id,
        park_mode=plan.park_mode,
        steps=[TaskStep(s.action, s.target, s.duration_s) for s in plan.steps],
    )


def _format_hex(raw: list[int]) -> str:
    return " ".join(f"{b:02X}" for b in raw)


def validate_boards(raw_boards: list[dict[str, Any]]) -> list[QrBoardConfig]:
    """Validate 1..4 QR boards and their per-board FRS-1 schedules."""
    if not isinstance(raw_boards, list) or not (1 <= len(raw_boards) <= MAX_QR_BOARDS):
        raise ValueError(f"二维码牌数量必须在 1~{MAX_QR_BOARDS} 之间")

    seen_ids: set[str] = set()
    parsed: list[QrBoardConfig] = []
    for bi, raw in enumerate(raw_boards):
        if not isinstance(raw, dict):
            raise ValueError(f"第 {bi + 1} 块二维码牌配置格式无效")
        bid = str(raw.get("id", "")).strip()
        if not bid or len(bid) > 48:
            raise ValueError(f"第 {bi + 1} 块二维码牌 id 不能为空且长度 <= 48")
        if bid in seen_ids:
            raise ValueError(f"二维码牌 id 重复: {bid}")
        seen_ids.add(bid)

        name = str(raw.get("name", "")).strip() or bid
        if len(name) > 48:
            raise ValueError(f"二维码牌「{bid}」名称长度不能超过 48")

        enabled = bool(raw.get("enabled", True))
        primary = bool(raw.get("primary", False))
        try:
            x_m = float(raw.get("x_m", 0.88))
            y_m = float(raw.get("y_m", 0.04))
            yaw_rad = float(raw.get("yaw_rad", 0.0))
        except (TypeError, ValueError) as exc:
            raise ValueError(f"二维码牌「{name}」坐标或朝向必须是数字") from exc
        if not (0.0 <= x_m <= 3.20) or not (0.0 <= y_m <= 2.40):
            raise ValueError(f"二维码牌「{name}」坐标超出场地范围 (0~3.20, 0~2.40)")
        if not math.isfinite(yaw_rad):
            raise ValueError(f"二维码牌「{name}」朝向无效")

        mode = str(raw.get("schedule_mode", "fixed")).strip().lower()
        if mode not in SCHEDULE_MODES:
            raise ValueError(f"二维码牌「{name}」调度模式无效: {mode}")
        loop_timeline = bool(raw.get("loop_timeline", True))

        raw_entries = raw.get("entries", [])
        if not isinstance(raw_entries, list) or not (1 <= len(raw_entries) <= MAX_BOARD_ENTRIES):
            raise ValueError(f"二维码牌「{name}」排程条目必须在 1~{MAX_BOARD_ENTRIES} 之间")

        entries: list[QrScheduleEntry] = []
        for ei, eraw in enumerate(raw_entries):
            if not isinstance(eraw, dict):
                raise ValueError(f"二维码牌「{name}」第 {ei + 1} 条排程格式无效")
            p_raw = eraw.get("plan", eraw)
            if not isinstance(p_raw, dict):
                raise ValueError(f"二维码牌「{name}」第 {ei + 1} 条任务格式无效")
            plan = validate_task_plan(
                p_raw.get("board_id", 0),
                p_raw.get("park_mode", "forward"),
                p_raw.get("steps", []),
            )
            try:
                dur = float(eraw.get("duration_s", 8.0))
            except (TypeError, ValueError) as exc:
                raise ValueError(f"二维码牌「{name}」第 {ei + 1} 条持续时长无效") from exc
            if not math.isfinite(dur) or dur < 1.0:
                raise ValueError(f"二维码牌「{name}」第 {ei + 1} 条持续时长必须 >= 1.0 秒")
            label = str(eraw.get("label", "")).strip() or describe_plan(plan)
            entries.append(QrScheduleEntry(label=label[:64], plan=plan, duration_s=dur))

        try:
            active_idx = int(raw.get("active_index", 0))
        except (TypeError, ValueError):
            active_idx = 0
        active_idx = max(0, min(active_idx, len(entries) - 1))

        parsed.append(
            QrBoardConfig(
                id=bid,
                name=name,
                enabled=enabled,
                primary=primary,
                x_m=x_m,
                y_m=y_m,
                yaw_rad=yaw_rad,
                schedule_mode=mode,  # type: ignore[arg-type]
                loop_timeline=loop_timeline,
                entries=entries,
                active_index=active_idx,
            )
        )

    # Ensure at most one enabled board is primary; if none, promote first enabled (or first).
    primary_found = False
    for b in parsed:
        if b.enabled and b.primary and not primary_found:
            primary_found = True
        else:
            b.primary = False
    if not primary_found:
        target = next((b for b in parsed if b.enabled), parsed[0])
        target.primary = True

    return parsed


def _default_board(initial_plan: TaskPlan) -> QrBoardConfig:
    slot = DEFAULT_BOARD_SLOTS[0]
    return QrBoardConfig(
        id=slot["id"],
        name=slot["name"],
        enabled=True,
        primary=True,
        x_m=slot["x_m"],
        y_m=slot["y_m"],
        yaw_rad=slot["yaw_rad"],
        schedule_mode="fixed",
        loop_timeline=True,
        entries=[
            QrScheduleEntry(
                label=describe_plan(initial_plan),
                plan=_copy_plan(initial_plan),
                duration_s=8.0,
            )
        ],
        active_index=0,
    )


class QrBoardManager:
    """Owns up to 4 physical QR boards, timeline/round-robin scheduling and TaskService sync."""

    def __init__(self, task_service: TaskService, data_dir: Path | None = None) -> None:
        self.task_service = task_service
        self.data_dir = data_dir
        self._store_path = (data_dir / "qr_boards.json") if data_dir is not None else None
        self.boards: list[QrBoardConfig] = []
        self.revision = 1
        self.sim_time_s = 0.0
        self.round_index = 0
        self._last_step: int | None = None
        self._manual_offset_s: dict[str, float] = {}
        self._load()

    def _load(self) -> None:
        if self._store_path is not None and self._store_path.is_file():
            try:
                raw = json.loads(self._store_path.read_text(encoding="utf-8"))
                items = raw.get("boards", [])
                if isinstance(items, list) and items:
                    self.boards = validate_boards(items)
                    self._sync_primary_to_task_service()
                    return
            except (OSError, ValueError):
                pass
        base_plan = self.task_service.ledger.plan or PRESETS["wait_final_forward"]
        self.boards = [_default_board(base_plan)]

    def _save(self) -> None:
        if self._store_path is None or self.data_dir is None:
            return
        self.data_dir.mkdir(parents=True, exist_ok=True)
        payload = {"version": 1, "boards": [b.to_dict() for b in self.boards]}
        tmp = self._store_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(self._store_path)

    def _primary_board(self) -> QrBoardConfig | None:
        return next((b for b in self.boards if b.enabled and b.primary), None) or (
            self.boards[0] if self.boards else None
        )

    def _sync_primary_to_task_service(self) -> None:
        primary = self._primary_board()
        if primary is None or not primary.entries:
            return
        entry = primary.active_entry()
        preset_name = (
            self.task_service.preset
            if self.task_service.preset in PRESETS and self.task_service.ledger.plan == entry.plan
            else f"{primary.id}#{primary.active_index + 1}"
        )
        self.task_service.sync_from_board_plan(_copy_plan(entry.plan), preset_name)

    def _entry_start_offset_s(self, board: QrBoardConfig, idx: int) -> float:
        return sum(max(1.0, e.duration_s) for e in board.entries[:idx])

    def _timeline_pos(self, board: QrBoardConfig, time_s: float) -> tuple[int, float | None]:
        n = len(board.entries)
        if n <= 1:
            return 0, None
        durations = [max(1.0, e.duration_s) for e in board.entries]
        total = sum(durations)
        t = max(0.0, time_s + self._manual_offset_s.get(board.id, 0.0))
        if board.loop_timeline:
            t %= total
        elif t >= total:
            return n - 1, None
        acc = 0.0
        for i, d in enumerate(durations):
            acc += d
            if t < acc - 1e-6:
                return i, round(max(0.0, acc - t), 2)
        return n - 1, None

    def tick(self, time_s: float, step: int) -> bool:
        """Advance round-robin and timeline schedules; returns True if any board changed."""
        changed = False
        primary_changed = False
        self.sim_time_s = float(time_s)

        is_new_round = step == 0 and self._last_step is not None and self._last_step > 0
        self._last_step = step

        if is_new_round:
            self.round_index += 1
            self._manual_offset_s.clear()
            for b in self.boards:
                if b.enabled and b.schedule_mode == "round_robin" and len(b.entries) > 1:
                    b.active_index = (b.active_index + 1) % len(b.entries)
                    changed = True
                    if b.primary:
                        primary_changed = True

        for b in self.boards:
            if b.enabled and b.schedule_mode == "timeline" and len(b.entries) > 1:
                idx, _ = self._timeline_pos(b, self.sim_time_s)
                if idx != b.active_index:
                    b.active_index = idx
                    changed = True
                    if b.primary:
                        primary_changed = True

        if changed:
            self.revision += 1
            if primary_changed:
                self._sync_primary_to_task_service()
        return changed

    def sync_from_task_service(self) -> None:
        """Mirror an external /api/task/* change back onto the primary board's active entry."""
        plan = self.task_service.ledger.plan
        primary = self._primary_board()
        if plan is None or primary is None or not primary.entries:
            return
        idx = max(0, min(primary.active_index, len(primary.entries) - 1))
        primary.entries[idx].plan = _copy_plan(plan)
        primary.entries[idx].label = describe_plan(plan)
        self.revision += 1
        self._save()

    def replace_boards(self, raw_boards: list[dict[str, Any]]) -> dict[str, Any]:
        boards = validate_boards(raw_boards)
        self.boards = boards
        self._manual_offset_s.clear()
        self.revision += 1
        self._save()
        self._sync_primary_to_task_service()
        return self.state()

    def activate_entry(self, board_id: str, entry_index: int) -> dict[str, Any]:
        board = next((b for b in self.boards if b.id == board_id), None)
        if board is None:
            raise KeyError(f"未知二维码牌: {board_id}")
        if not (0 <= entry_index < len(board.entries)):
            raise ValueError(f"条目索引越界: {entry_index}")
        board.active_index = entry_index
        if board.schedule_mode == "timeline" and len(board.entries) > 1:
            # Shift timeline phase so the manually selected entry starts immediately at current time.
            desired_start = self._entry_start_offset_s(board, entry_index)
            self._manual_offset_s[board.id] = desired_start - self.sim_time_s
        self.revision += 1
        self._save()
        if board.primary:
            self._sync_primary_to_task_service()
        return self.state()

    def reset_defaults(self) -> dict[str, Any]:
        base_plan = PRESETS["wait_final_forward"]
        self.boards = [_default_board(base_plan)]
        self._manual_offset_s.clear()
        self.revision += 1
        self._save()
        self._sync_primary_to_task_service()
        return self.state()

    def state(self) -> dict[str, Any]:
        out_boards: list[dict[str, Any]] = []
        for slot, b in enumerate(self.boards):
            entry = b.active_entry()
            raw = payload_bytes(entry.plan)
            next_switch: float | None = None
            if b.enabled and b.schedule_mode == "timeline" and len(b.entries) > 1:
                _, next_switch = self._timeline_pos(b, self.sim_time_s)
            data = b.to_dict()
            data.update(
                {
                    "slot": slot,
                    "active_label": entry.label,
                    "active_plan": entry.plan.to_dict(),
                    "active_matrix": plan_to_matrix(entry.plan),
                    "active_hex": _format_hex(raw),
                    "next_switch_in_s": next_switch,
                    "entry_summaries": [describe_plan(e.plan) for e in b.entries],
                }
            )
            out_boards.append(data)
        return {
            "revision": self.revision,
            "sim_time_s": round(self.sim_time_s, 2),
            "round_index": self.round_index,
            "boards": out_boards,
        }


__all__ = [
    "DEFAULT_BOARD_SLOTS",
    "MAX_BOARD_ENTRIES",
    "MAX_QR_BOARDS",
    "SCHEDULE_MODES",
    "SIDE_STOP_DURATION",
    "QrBoardConfig",
    "QrBoardManager",
    "QrScheduleEntry",
    "validate_boards",
]
