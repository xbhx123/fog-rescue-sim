"""Manual keyboard (WASD / Arrow keys) test-driving controller."""

from __future__ import annotations

import math

from backend.agents.base import BaseAgent, register_agent
from backend.schema.models import ControlCommand, ManualInput


@register_agent
class ManualKeyboardAgent(BaseAgent):
    agent_id = "manual_keyboard"
    display_name = "手动试驾（WASD / 方向键）"
    description = "在赛道拓扑上实时驾驶小车，对照第一视角与全局俯视图。"

    def __init__(self, max_speed_mps: float = 1.40, max_steer_deg: float = 23.79) -> None:
        self.max_speed_mps = max_speed_mps
        self.max_steer_rad = math.radians(max_steer_deg)
        self._input = ManualInput()

    def set_input(self, manual_input: ManualInput) -> None:
        self._input = manual_input

    def reset(self) -> None:
        self._input = ManualInput()

    def step(self, dt: float) -> ControlCommand:
        return ControlCommand(
            target_v_mps=self._input.throttle * self.max_speed_mps,
            target_steer_rad=self._input.steer * self.max_steer_rad,
        )
