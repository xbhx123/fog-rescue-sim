"""External dual-node SIL/HIL control agents (receive commands from RTOS+C ctrl node)."""

from __future__ import annotations

import math
import time

from backend.agents.base import BaseAgent, register_agent
from backend.schema.models import ControlCommand


@register_agent
class ExternalHilAgent(BaseAgent):
    agent_id = "external_hil"
    display_name = "外部双端联调 (RTOS+Linux)"
    description = "通过 UDP 硬件总线接收外部 RTOS+C 控制节点的速度与转向指令，并通过 /ws/fpv_out 推送 FPV 画面给外部 Linux+DL 算法节点（零真值旁路）。"

    WATCHDOG_TIMEOUT_S = 0.50

    def __init__(self, max_speed_mps: float = 1.20, max_steer_deg: float = 23.79) -> None:
        self.max_speed_mps = max_speed_mps
        self.max_steer_rad = math.radians(max_steer_deg)
        self._target_v = 0.0
        self._target_steer = 0.0
        self._ctrl_flags = 0
        self._last_cmd_ts = 0.0

    def set_command(self, target_v_mps: float, target_steer_rad: float, ctrl_flags: int = 0) -> None:
        self._target_v = max(-0.50, min(self.max_speed_mps, float(target_v_mps)))
        self._target_steer = max(-self.max_steer_rad, min(self.max_steer_rad, float(target_steer_rad)))
        self._ctrl_flags = int(ctrl_flags) & 0xFF
        self._last_cmd_ts = time.monotonic()

    @property
    def ctrl_flags(self) -> int:
        return self._ctrl_flags

    @property
    def last_cmd_age_s(self) -> float | None:
        if self._last_cmd_ts <= 0.0:
            return None
        return max(0.0, time.monotonic() - self._last_cmd_ts)

    def reset(self) -> None:
        self._target_v = 0.0
        self._target_steer = 0.0
        self._ctrl_flags = 0
        self._last_cmd_ts = 0.0

    def step(self, dt: float) -> ControlCommand:
        age = self.last_cmd_age_s
        if age is None or age > self.WATCHDOG_TIMEOUT_S:
            return ControlCommand(target_v_mps=0.0, target_steer_rad=self._target_steer)
        return ControlCommand(target_v_mps=self._target_v, target_steer_rad=self._target_steer)


@register_agent
class AlgoV1VisionAgent(ExternalHilAgent):
    agent_id = "algo_v1_vision"
    display_name = "视觉算法 v1 (RTOS+Linux)"
    description = "一键启动真实双端联调（C 控制节点 ctrl_rtos_sim + Python 零真值视觉/IMU/ToF 算法），直接通过浏览器 FPV 画面驱动。"


@register_agent
class AlgoV2VisionAgent(AlgoV1VisionAgent):
    agent_id = "algo_v2_vision"
    display_name = "视觉 v2 (数字识别 + 时序任务)"
    description = "视觉 v2：在 v1 基础上支持提示板时序任务、侧车位停靠、正向/倒车入库与随机轮换车位数字识别。"


@register_agent
class AlgoV3VisionAgent(AlgoV2VisionAgent):
    agent_id = "algo_v3_vision"
    display_name = "视觉 v3 (C1 物理闭环)"
    description = "视觉 v3：面向博思威龙 C1（23.79° / R_min=0.4537m）重构的零真值闭环规划器，支持臂长精确雾区避障、三点掉头、A/B 侧停、双向走廊重定位与光学深度入库。"
