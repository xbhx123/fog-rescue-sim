"""FRS-1 task plan with parking direction (forward / reverse), matrix and ledger."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

PARK_MODES: tuple[str, ...] = ("forward", "reverse")
BAY_LABELS: tuple[str, ...] = ("1", "2", "3", "4")
TASK_MATRIX_SIZE = 21
WAIT_DURATIONS = (0.5, 1.0, 1.5, 2.0)
SIDE_STOP_DURATION = 0.8
STOP_BOX = (0.62, 0.05, 0.96, 0.36)  # x0, y0, x1, y1: hint-board stop zone before the SW corner

StepAction = Literal["wait", "side_stop", "final_bay"]
ParkMode = Literal["forward", "reverse"]


@dataclass
class TaskStep:
    action: StepAction
    target: str = ""
    duration_s: float = 0.0


@dataclass
class TaskPlan:
    board_id: int
    park_mode: ParkMode
    steps: list[TaskStep]

    def to_dict(self) -> dict[str, Any]:
        return {
            "board_id": self.board_id,
            "park_mode": self.park_mode,
            "steps": [
                {"action": s.action, "target": s.target, "duration_s": s.duration_s}
                for s in self.steps
            ],
        }


def _crc8(data: list[int]) -> int:
    crc = 0
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def _step_byte(step: TaskStep) -> int:
    if step.action == "wait":
        code = 0
        dur = min(range(4), key=lambda i: abs(WAIT_DURATIONS[i] - step.duration_s))
        if step.duration_s <= 0:
            dur = 0
        return (code << 5) | (0 << 2) | dur
    if step.action == "side_stop":
        bay = 1 if str(step.target).upper() == "B" else 0
        return (1 << 5) | (bay << 2)
    bay = BAY_LABELS.index(str(step.target)) if str(step.target) in BAY_LABELS else 3
    return (2 << 5) | (bay << 2)


def payload_bytes(plan: TaskPlan) -> list[int]:
    """FRS-1 raw bytes: FR | version 1 | board_id | park_mode | step_count | steps | crc8."""
    raw: list[int] = [0x46, 0x52, 0x01, plan.board_id & 0xFF]
    steps = plan.steps[:6]
    mode_bit = 0 if plan.park_mode == "forward" else 1
    raw.append((mode_bit << 7) | ((len(steps) & 0x07) << 3))
    raw.extend(_step_byte(s) for s in steps)
    raw.append(_crc8(raw))
    return raw


def payload_bits(plan: TaskPlan) -> list[int]:
    """FRS-1 payload: FR | version 1 | board_id | park_mode | step_count | steps | crc8."""
    bits: list[int] = []
    for byte in payload_bytes(plan):
        bits.extend((byte >> (7 - i)) & 1 for i in range(8))
    return bits


def _finder(x0: int, y0: int) -> set[tuple[int, int]]:
    cells: set[tuple[int, int]] = set()
    for r in range(7):
        for c in range(7):
            border = r in (0, 6) or c in (0, 6)
            inner = 2 <= r <= 4 and 2 <= c <= 4
            if border or inner:
                cells.add((y0 + r, x0 + c))
    return cells


def plan_to_matrix(plan: TaskPlan) -> list[list[int]]:
    """21x21 QR-style module matrix: three finders, timing lines and payload bits."""
    n = TASK_MATRIX_SIZE
    m = [[0] * n for _ in range(n)]
    reserved: set[tuple[int, int]] = set()
    finders = _finder(0, 0) | _finder(n - 7, 0) | _finder(0, n - 7)
    for r, c in finders:
        m[r][c] = 1
    for y in range(0, 9):
        for x in range(0, 9):
            reserved.add((y, x))
    for y in range(0, 9):
        for x in range(n - 8, n):
            reserved.add((y, x))
    for y in range(n - 8, n):
        for x in range(0, 9):
            reserved.add((y, x))
    for x in range(8, n - 8):
        m[6][x] = 1 if x % 2 == 0 else 0
    for y in range(8, n - 8):
        m[y][6] = 1 if y % 2 == 0 else 0
    bits = payload_bits(plan)
    idx = 0
    for y in range(n):
        for x in range(n):
            if (y, x) in reserved or y == 6 or x == 6:
                continue
            if idx < len(bits):
                m[y][x] = bits[idx]
                idx += 1
    return m


PRESETS: dict[str, TaskPlan] = {
    "wait_final_forward": TaskPlan(0x21, "forward", [TaskStep("wait", duration_s=1.0), TaskStep("final_bay", "4")]),
    "wait_final_reverse": TaskPlan(0x42, "reverse", [TaskStep("wait", duration_s=1.0), TaskStep("final_bay", "4")]),
    "wait_sideB_forward": TaskPlan(
        0x35, "forward", [TaskStep("wait", duration_s=1.0), TaskStep("side_stop", "B", SIDE_STOP_DURATION), TaskStep("final_bay", "2")]
    ),
    "wait_sideA_reverse": TaskPlan(
        0x53, "reverse", [TaskStep("wait", duration_s=0.5), TaskStep("side_stop", "A", SIDE_STOP_DURATION), TaskStep("final_bay", "1")]
    ),
}

PRESET_LABELS: dict[str, str] = {
    "wait_final_forward": "等待 1.0s → 正向入 4 号位",
    "wait_final_reverse": "等待 1.0s → 倒车入 4 号位",
    "wait_sideB_forward": "等待 1.0s → B 侧停 → 正向入 2 号位",
    "wait_sideA_reverse": "等待 0.5s → A 侧停 → 倒车入 1 号位",
}


def validate_task_plan(board_id: int, park_mode: str, steps: list[dict[str, Any]]) -> TaskPlan:
    """Validate and normalize a custom FRS-1 timing task plan."""
    try:
        bid = int(board_id)
    except (TypeError, ValueError) as exc:
        raise ValueError("board_id 必须是 0~255 的整数") from exc
    if not (0 <= bid <= 255):
        raise ValueError("board_id 必须在 0~255 之间")
    mode = str(park_mode).strip().lower()
    if mode not in PARK_MODES:
        raise ValueError(f"park_mode 必须是 {PARK_MODES} 之一，收到: {park_mode}")
    if not isinstance(steps, list) or not (1 <= len(steps) <= 6):
        raise ValueError("步骤数量必须在 1~6 之间")

    norm_steps: list[TaskStep] = []
    for i, raw in enumerate(steps):
        if not isinstance(raw, dict):
            raise ValueError(f"第 {i + 1} 步格式无效")
        action = str(raw.get("action", "")).strip()
        if action == "wait":
            try:
                dur = float(raw.get("duration_s", 1.0))
            except (TypeError, ValueError) as exc:
                raise ValueError(f"第 {i + 1} 步等待时长无效") from exc
            matched = next((d for d in WAIT_DURATIONS if abs(d - dur) < 1e-3), None)
            if matched is None:
                raise ValueError(
                    f"第 {i + 1} 步等待时长必须是 {WAIT_DURATIONS} 之一，收到: {dur}"
                )
            norm_steps.append(TaskStep("wait", "", matched))
        elif action == "side_stop":
            target = str(raw.get("target", "")).strip().upper()
            if target not in ("A", "B"):
                raise ValueError(f"第 {i + 1} 步侧车位目标必须是 A 或 B，收到: {target}")
            norm_steps.append(TaskStep("side_stop", target, SIDE_STOP_DURATION))
        elif action == "final_bay":
            target = str(raw.get("target", "")).strip()
            if target not in BAY_LABELS:
                raise ValueError(f"第 {i + 1} 步目标车位必须是 {BAY_LABELS} 之一，收到: {target}")
            norm_steps.append(TaskStep("final_bay", target, 0.0))
        else:
            raise ValueError(f"第 {i + 1} 步动作未知: {action}")
    return TaskPlan(bid, mode, norm_steps)  # type: ignore[arg-type]


def describe_plan(plan: TaskPlan) -> str:
    """Return a concise Chinese summary of a timing task plan."""
    mode_text = "倒车入" if plan.park_mode == "reverse" else "正向入"
    parts: list[str] = []
    for step in plan.steps:
        if step.action == "wait":
            parts.append(f"等待 {step.duration_s:.1f}s")
        elif step.action == "side_stop":
            parts.append(f"{step.target} 侧停")
        else:
            parts.append(f"{mode_text} {step.target} 号位")
    return " → ".join(parts) if parts else "空任务"


def _in_rect(x: float, y: float, rect: tuple[float, float, float, float]) -> bool:
    x0, y0, x1, y1 = rect
    return x0 <= x <= x1 and y0 <= y <= y1


@dataclass
class TaskLedger:
    """Independent simulator-side verifier for the ordered timing tasks."""

    bays: dict[str, tuple[float, float, float, float]]
    side_bays: dict[str, tuple[float, float, float, float]]
    plan: TaskPlan | None = None
    step_index: int = 0
    step_elapsed_s: float = 0.0
    completed: list[dict[str, Any]] = field(default_factory=list)
    violations: list[str] = field(default_factory=list)
    _last_time: float | None = None
    _last_step: int | None = None

    def reset(self, plan: TaskPlan | None = None) -> None:
        if plan is not None:
            self.plan = plan
        self.step_index = 0
        self.step_elapsed_s = 0.0
        self.completed = []
        self.violations = []
        self._last_time = None
        self._last_step = None

    @property
    def done(self) -> bool:
        return self.plan is not None and self.step_index >= len(self.plan.steps)

    def _condition(self, step: TaskStep, frame: dict[str, Any], dt: float) -> bool:
        x, y = float(frame.get("x_m", 0.0)), float(frame.get("y_m", 0.0))
        stopped = abs(float(frame.get("v_mps", 0.0))) < 0.05
        if step.action == "wait":
            if _in_rect(x, y, STOP_BOX) and stopped:
                self.step_elapsed_s += dt
            else:
                self.step_elapsed_s = 0.0
            return self.step_elapsed_s >= step.duration_s
        if step.action == "side_stop":
            rect = self.side_bays.get(str(step.target).upper())
            # Allow a 5 cm centre tolerance at the open bay mouth (car centre may sit just
            # outside the painted rectangle while the body is inside the side bay).
            inside = bool(rect) and _in_rect(x, y, (rect[0] - 0.05, rect[1] - 0.16, rect[2] + 0.05, rect[3] + 0.16))
            if inside and stopped:
                self.step_elapsed_s += dt
            else:
                self.step_elapsed_s = 0.0
            return self.step_elapsed_s >= SIDE_STOP_DURATION
        if step.action == "final_bay":
            rect = self.bays.get(str(step.target))
            if rect and _in_rect(x, y, rect) and stopped:
                self.step_elapsed_s += dt
            else:
                self.step_elapsed_s = 0.0
            if self.step_elapsed_s >= 2.0 and frame.get("dwell_status") == "completed":
                if "yaw_rad" in frame and self.plan is not None:
                    yaw = float(frame["yaw_rad"])
                    south_component = -math.sin(yaw)
                    want_reverse = self.plan.park_mode == "reverse"
                    ok_dir = (south_component <= -0.70) if want_reverse else (south_component >= 0.70)
                    if not ok_dir:
                        msg = f"要求{'倒车' if want_reverse else '正向'}入库，实际姿态不符"
                        if msg not in self.violations:
                            self.violations.append(msg)
                        return False
                return True
            return False
        return False

    def tick(self, frame: dict[str, Any]) -> None:
        step_no = int(frame.get("step", 0))
        if step_no == 0 and self._last_step not in (None, 0):
            self.reset()
        self._last_step = step_no
        if self.plan is None or self.done:
            return
        now = float(frame.get("time_s", 0.0))
        dt = 0.0 if self._last_time is None else max(0.0, min(0.2, now - self._last_time))
        self._last_time = now
        step = self.plan.steps[self.step_index]
        # A wrong-bay park before the expected final step is an out-of-order violation.
        if step.action == "final_bay" and float(frame.get("time_s", 0.0)) > 0:
            if abs(float(frame.get("v_mps", 0.0))) < 0.05:
                for label, rect in self.bays.items():
                    if label != str(step.target) and _in_rect(float(frame["x_m"]), float(frame["y_m"]), rect):
                        msg = f"停入 {label} 号位但任务要求 {step.target} 号位"
                        if msg not in self.violations:
                            self.violations.append(msg)
        if self._condition(step, frame, dt):
            self.completed.append(
                {"index": self.step_index, "action": step.action, "target": step.target, "time_s": now}
            )
            self.step_index += 1
            self.step_elapsed_s = 0.0

    def status(self) -> dict[str, Any]:
        steps = []
        for i, step in enumerate(self.plan.steps if self.plan else []):
            state = "done" if i < self.step_index else ("active" if i == self.step_index else "pending")
            steps.append({"action": step.action, "target": step.target, "duration_s": step.duration_s, "state": state})
        return {
            "step_index": self.step_index,
            "total": len(self.plan.steps) if self.plan else 0,
            "done": self.done,
            "step_elapsed_s": round(self.step_elapsed_s, 2),
            "steps": steps,
            "violations": list(self.violations),
            "completed": list(self.completed),
        }


class TaskService:
    """Owns the current hint-board task preset, custom presets, matrix and live ledger."""

    def __init__(
        self,
        track: dict[str, Any],
        preset: str = "wait_final_forward",
        data_dir: Path | None = None,
    ) -> None:
        self.bay_slots = [
            (float(b["x0_m"]), float(b["y0_m"]), float(b["x1_m"]), float(b["y1_m"]))
            for b in track.get("parking_bays", [])
        ]
        self.bays = {
            str(b.get("label", i + 1)): self.bay_slots[i]
            for i, b in enumerate(track.get("parking_bays", []))
        }
        self.side_bays = {
            str(b["label"]).upper(): (float(b["x0_m"]), float(b["y0_m"]), float(b["x1_m"]), float(b["y1_m"]))
            for b in track.get("side_bays", [])
        }
        self.data_dir = data_dir
        self._store_path = (data_dir / "custom_tasks.json") if data_dir is not None else None
        self.custom_presets: dict[str, TaskPlan] = {}
        self._load_custom_presets()
        self._is_custom_active = False
        if preset in PRESETS:
            self.preset = preset
            plan = PRESETS[preset]
        elif preset in self.custom_presets:
            self.preset = preset
            plan = self.custom_presets[preset]
        else:
            self.preset = "wait_final_forward"
            plan = PRESETS[self.preset]
        self.ledger = TaskLedger(self.bays, self.side_bays, plan=plan)

    def _load_custom_presets(self) -> None:
        if self._store_path is None or not self._store_path.is_file():
            return
        try:
            raw = json.loads(self._store_path.read_text(encoding="utf-8"))
            items = raw.get("presets", {})
            if not isinstance(items, dict):
                return
            for name, payload in items.items():
                if not isinstance(name, str) or name in PRESETS or not isinstance(payload, dict):
                    continue
                try:
                    plan = validate_task_plan(
                        payload.get("board_id", 0),
                        payload.get("park_mode", "forward"),
                        payload.get("steps", []),
                    )
                    self.custom_presets[name] = plan
                except ValueError:
                    continue
        except (OSError, ValueError):
            self.custom_presets = {}

    def _save_custom_presets(self) -> None:
        if self._store_path is None or self.data_dir is None:
            return
        self.data_dir.mkdir(parents=True, exist_ok=True)
        payload = {
            "version": 1,
            "presets": {name: plan.to_dict() for name, plan in self.custom_presets.items()},
        }
        tmp = self._store_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(self._store_path)

    def set_preset(self, name: str) -> None:
        if name in PRESETS:
            plan = PRESETS[name]
            self._is_custom_active = False
        elif name in self.custom_presets:
            plan = self.custom_presets[name]
            self._is_custom_active = False
        else:
            raise KeyError(f"未知任务预设: {name}")
        self.preset = name
        self.ledger.reset(plan=plan)

    def set_custom_plan(self, plan: TaskPlan, save_name: str | None = None) -> None:
        """Apply a validated custom timing plan, optionally saving it as a named preset."""
        if save_name is not None:
            name = save_name.strip()
            if name:
                if len(name) > 64:
                    raise ValueError("预设名称长度不能超过 64 个字符")
                if name in PRESETS:
                    raise ValueError(f"预设名称「{name}」与内置预设重名")
                if name == "custom" or "/" in name or "\\" in name:
                    raise ValueError("预设名称不能为 custom，也不能包含 / 或 \\")
                self.custom_presets[name] = plan
                self._save_custom_presets()
                self.preset = name
                self._is_custom_active = False
                self.ledger.reset(plan=plan)
                return
        self.preset = "custom"
        self._is_custom_active = True
        self.ledger.reset(plan=plan)

    def delete_custom_preset(self, name: str) -> None:
        if name in PRESETS:
            raise ValueError("内置预设不可删除")
        if name not in self.custom_presets:
            raise KeyError(f"未知自定义预设: {name}")
        self.custom_presets.pop(name)
        self._save_custom_presets()
        if self.preset == name:
            self.preset = "wait_final_forward"
            self._is_custom_active = False
            self.ledger.reset(plan=PRESETS[self.preset])

    def list_presets(self) -> list[dict[str, Any]]:
        items: list[dict[str, Any]] = []
        for name, plan in PRESETS.items():
            items.append(
                {
                    "name": name,
                    "label": PRESET_LABELS.get(name, describe_plan(plan)),
                    "builtin": True,
                    "plan": plan.to_dict(),
                }
            )
        for name, plan in self.custom_presets.items():
            items.append(
                {
                    "name": name,
                    "label": describe_plan(plan),
                    "builtin": False,
                    "plan": plan.to_dict(),
                }
            )
        return items

    def sync_from_board_plan(self, plan: TaskPlan, preset_name: str = "qr_board") -> None:
        """Apply an active primary QR-board plan to the ledger without altering saved presets."""
        self.preset = preset_name
        self._is_custom_active = preset_name not in PRESETS and preset_name not in self.custom_presets
        self.ledger.reset(plan=plan)

    def tick(self, frame: Any) -> None:
        data = frame.model_dump() if hasattr(frame, "model_dump") else frame
        labels = data.get("bay_numbers") or []
        if len(labels) == len(self.bay_slots):
            # Numbers on physical bays may be shuffled every v2 round; rebuild label -> rect map.
            self.bays = {str(label): rect for label, rect in zip(labels, self.bay_slots)}
            self.ledger.bays = self.bays
        self.ledger.tick(data)

    def current(self) -> dict[str, Any]:
        plan = self.ledger.plan or PRESETS["wait_final_forward"]
        is_builtin = (not self._is_custom_active) and (self.preset in PRESETS)
        label = (
            PRESET_LABELS.get(self.preset, describe_plan(plan))
            if is_builtin
            else describe_plan(plan)
        )
        return {
            "preset": self.preset,
            "label": label,
            "builtin": is_builtin,
            "plan": plan.to_dict(),
            "matrix": plan_to_matrix(plan),
            "ledger": self.ledger.status(),
            "stop_box": list(STOP_BOX),
        }


def step_from_byte(code: int) -> dict[str, Any] | None:
    """Decode one FRS-1 step byte into {action, target, duration_s}."""
    action = (code >> 5) & 0x07
    param = (code >> 2) & 0x07
    dur = code & 0x03
    if action == 0:
        return {"action": "wait", "target": "", "duration_s": WAIT_DURATIONS[dur]}
    if action == 1:
        return {"action": "side_stop", "target": "B" if param == 1 else "A", "duration_s": SIDE_STOP_DURATION}
    if action == 2:
        return {"action": "final_bay", "target": BAY_LABELS[param] if param < 4 else "4", "duration_s": 0.0}
    return None
