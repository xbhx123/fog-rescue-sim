"""Manual keyboard (WASD / Arrow keys) agent for interactive IDE debugging."""

from __future__ import annotations

import math

from backend.agents.base import BaseAgent, register_agent
from backend.schema.models import ControlCommand, ManualInput, ObservationPacket


@register_agent
class ManualKeyboardAgent(BaseAgent):
    agent_id = "manual_keyboard"
    display_name = "手动驾驶（WASD / 方向键）"
    description = "通过浏览器键盘实时遥控小车驶入雾区、测试 ToF 测距与手机双 720×540 画面变化。"

    def __init__(self, max_speed_mps: float = 0.70, max_steer_deg: float = 30.0) -> None:
        self.max_speed_mps = max_speed_mps
        self.max_steer_rad = math.radians(max_steer_deg)
        self._input = ManualInput()

    def set_input(self, manual_input: ManualInput) -> None:
        self._input = manual_input

    def reset(self) -> None:
        self._input = ManualInput()

    def step(self, obs: ObservationPacket, dt: float) -> ControlCommand:
        target_v = self._input.throttle * self.max_speed_mps
        target_steer = self._input.steer * self.max_steer_rad
        return ControlCommand(
            target_v_mps=target_v,
            target_steer_rad=target_steer,
            ctrl_state="MANUAL_FOG" if obs.fog_alpha > 0.25 else "MANUAL_DRIVE",
        )
