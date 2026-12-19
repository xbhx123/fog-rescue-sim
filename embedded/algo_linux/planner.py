"""Mission planner running ONLY on PerceptionResult + TelemMsg (strictly zero ground truth)."""

from __future__ import annotations

import math

from embedded.algo_linux.perception import PerceptionResult
from embedded.algo_linux.proto import CmdMsg, TelemMsg


class MissionPlanner:
    """Generic reactive cruise + ToF obstacle avoidance planner."""

    def __init__(self, cruise_v_mps: float = 0.36, max_steer_deg: float = 28.0) -> None:
        self.cruise_v_mps = cruise_v_mps
        self.max_steer_rad = math.radians(max_steer_deg)

    def compute(self, perc: PerceptionResult, telem: TelemMsg | None, fps_x10: int = 300) -> CmdMsg:
        # Wait safely until we have live telemetry from ctrl_rtos
        if telem is None:
            return CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=fps_x10)

        target_v = self.cruise_v_mps
        target_steer = max(-self.max_steer_rad, min(self.max_steer_rad, perc.lane_error * 0.45))

        # Reactive ToF avoidance (works identically inside dense fog!)
        if perc.tof_center_m < 0.24:
            target_v = 0.14
            # Steer toward whichever side has more clearance
            target_steer = 0.42 if perc.tof_left_m >= perc.tof_right_m else -0.42
        elif perc.tof_min_m < 0.50:
            target_v = min(target_v, 0.26)
            bias = (perc.tof_left_m - perc.tof_right_m) * 0.55
            target_steer = max(-self.max_steer_rad, min(self.max_steer_rad, target_steer + bias))

        return CmdMsg(
            target_v_mps=target_v,
            target_steer_rad=target_steer,
            algo_fps_x10=fps_x10,
        )
