"""Pure-vision baseline agent: tracks road in clear sight, goes blind in whiteout
and ignores ToF range sensors -> demonstrates collision risk on physical cylinder.
"""

from __future__ import annotations

import math

from backend.agents.base import BaseAgent, register_agent
from backend.schema.models import ControlCommand, ObservationPacket


@register_agent
class PureVisionBaselineAgent(BaseAgent):
    agent_id = "baseline_vision_only"
    display_name = "纯视觉基线（无测距避障）"
    description = "仅依赖车载视觉车道线循迹；进入近全白雾区后失去视觉线索且忽略 ToF 测距，直行盲走。"

    def __init__(self, wheelbase_m: float = 0.18, lookahead_m: float = 0.34) -> None:
        self.wheelbase_m = wheelbase_m
        self.lookahead_m = lookahead_m

    def step(self, obs: ObservationPacket, dt: float) -> ControlCommand:
        if obs.visual_confidence >= 0.35 and obs.visual_lookahead_heading_err_rad is not None:
            curv = 2.0 * math.sin(obs.visual_lookahead_heading_err_rad) / self.lookahead_m
            steer = math.atan(self.wheelbase_m * curv)
            in_curve = abs(obs.visual_road_curvature_inv_m or 0.0) > 0.3
            target_v = 0.46 if in_curve else 0.62
            return ControlCommand(target_v_mps=target_v, target_steer_rad=steer, ctrl_state="VISION_TRACK")

        # Blind in fog whiteout: holds straight steering and ignores ToF
        return ControlCommand(target_v_mps=0.62, target_steer_rad=0.0, ctrl_state="WHITEOUT_BLIND")
