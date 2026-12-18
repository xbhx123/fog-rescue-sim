"""Fused Vision + IMU Dead-Reckoning + ToF Corridor Avoidance agent.

Operates strictly from ObservationPacket (zero ground-truth obstacle leakage):
- Clear vision: curvature-regulated Pure Pursuit while continuously updating an
  IMU-anchored local tangent reference.
- Fog whiteout: switches to IMU dead-reckoning along the pre-fog tangent plus
  ToF corridor free-space moment avoidance around physical cylinders.
"""

from __future__ import annotations

import math

from backend.agents.base import BaseAgent, register_agent
from backend.schema.coords import wrap_angle
from backend.schema.models import ControlCommand, ObservationPacket


@register_agent
class FusedVisionTofImuAgent(BaseAgent):
    agent_id = "fused_vision_tof_imu"
    display_name = "融合避障（视觉 + 航位 + ToF）"
    description = "清晰视野下视觉循迹并锚定航位切线；进入白雾后切换 IMU 航位推算 + ToF 走廊测距避障，出雾恢复视觉。"

    def __init__(self, wheelbase_m: float = 0.18, lookahead_m: float = 0.34) -> None:
        self.wheelbase_m = wheelbase_m
        self.lookahead_m = lookahead_m
        self.reset()

    def reset(self) -> None:
        self._avoid_offset_m = 0.0
        self._avoid_until_s = -1.0
        self._odom_dist_m = 0.0
        self._last_odom: tuple[float, float] | None = None
        self._anchor_valid = False
        self._anchor_x = 0.0
        self._anchor_y = 0.0
        self._anchor_road_yaw = 0.0

    def _update_anchor_from_vision(self, obs: ObservationPacket) -> None:
        if (
            obs.visual_confidence >= 0.45
            and obs.visual_heading_error_rad is not None
            and obs.visual_cross_track_error_m is not None
        ):
            # road_yaw = odom_yaw - heading_error (where heading_error = yaw - road_yaw)
            road_yaw = wrap_angle(obs.imu_odom.odom_yaw_rad - obs.visual_heading_error_rad)
            # Project odom position back to centerline along road normal
            nx = -math.sin(road_yaw)
            ny = math.cos(road_yaw)
            self._anchor_x = obs.imu_odom.odom_x_m - obs.visual_cross_track_error_m * nx
            self._anchor_y = obs.imu_odom.odom_y_m - obs.visual_cross_track_error_m * ny
            self._anchor_road_yaw = road_yaw
            self._anchor_valid = True

    def _dead_reckoning_steer(self, obs: ObservationPacket, target_offset_m: float) -> float:
        if not self._anchor_valid:
            return 0.0
        dx = obs.imu_odom.odom_x_m - self._anchor_x
        dy = obs.imu_odom.odom_y_m - self._anchor_y
        cos_r = math.cos(self._anchor_road_yaw)
        sin_r = math.sin(self._anchor_road_yaw)
        # Progress along pre-fog tangent & lateral error
        s_prog = dx * cos_r + dy * sin_r
        # Target point ahead on pre-fog tangent shifted laterally by target_offset_m
        la = 0.28
        tx = self._anchor_x + (s_prog + la) * cos_r - target_offset_m * sin_r
        ty = self._anchor_y + (s_prog + la) * sin_r + target_offset_m * cos_r
        vx = tx - obs.imu_odom.odom_x_m
        vy = ty - obs.imu_odom.odom_y_m
        c_y = math.cos(obs.imu_odom.odom_yaw_rad)
        s_y = math.sin(obs.imu_odom.odom_yaw_rad)
        lx = vx * c_y + vy * s_y
        ly = -vx * s_y + vy * c_y
        ld = max(0.08, math.hypot(lx, ly))
        curv = 2.0 * ly / (ld * ld)
        return math.atan(self.wheelbase_m * curv)

    def step(self, obs: ObservationPacket, dt: float) -> ControlCommand:
        if self._last_odom is not None:
            self._odom_dist_m += math.hypot(
                obs.imu_odom.odom_x_m - self._last_odom[0],
                obs.imu_odom.odom_y_m - self._last_odom[1],
            )
        self._last_odom = (obs.imu_odom.odom_x_m, obs.imu_odom.odom_y_m)

        self._update_anchor_from_vision(obs)

        front_hits = [
            r
            for r in obs.tof_readings
            if r.hit and abs(r.angle_local_rad) <= math.radians(24.0)
        ]
        corridor_hits = [
            r
            for r in front_hits
            if r.distance_m < 0.66 and abs(r.distance_m * math.sin(r.angle_local_rad)) < 0.21
        ]
        min_corridor_tof = min((r.distance_m for r in corridor_hits), default=1.60)

        if corridor_hits:
            if abs(self._avoid_offset_m) < 0.05:
                free_bias = sum(r.distance_m * math.sin(r.angle_local_rad) for r in obs.tof_readings)
                if abs(free_bias) < 0.15:
                    self._avoid_offset_m = 0.26
                else:
                    self._avoid_offset_m = 0.26 if free_bias > 0.0 else -0.26
            # Hold lateral offset until IMU odometry confirms vehicle passed obstacle length
            self._avoid_until_s = max(
                self._avoid_until_s,
                self._odom_dist_m + min_corridor_tof + 0.48,
            )
        elif self._odom_dist_m >= self._avoid_until_s:
            self._avoid_offset_m *= 0.88
            if abs(self._avoid_offset_m) < 0.01:
                self._avoid_offset_m = 0.0

        in_avoid = abs(self._avoid_offset_m) > 0.06
        if in_avoid:
            target_v = 0.30 if min_corridor_tof < 0.55 else 0.38
            ctrl_state = "TOF_AVOID_IN_FOG" if obs.fog_alpha > 0.25 else "TOF_AVOID"
        elif obs.fog_alpha > 0.25 or obs.visual_lookahead_heading_err_rad is None:
            target_v = 0.40
            ctrl_state = "IMU_DR_IN_FOG"
        else:
            in_curve = abs(obs.visual_road_curvature_inv_m or 0.0) > 0.3
            target_v = 0.46 if in_curve else 0.64
            ctrl_state = "VISION_TRACK"

        if (
            obs.visual_confidence >= 0.35
            and obs.visual_lookahead_heading_err_rad is not None
            and not in_avoid
        ):
            in_curve = abs(obs.visual_road_curvature_inv_m or 0.0) > 0.3
            la = 0.26 if in_curve else self.lookahead_m
            curv = 2.0 * math.sin(obs.visual_lookahead_heading_err_rad) / la
            steer = math.atan(self.wheelbase_m * curv)
        else:
            steer = self._dead_reckoning_steer(obs, self._avoid_offset_m)

        return ControlCommand(target_v_mps=target_v, target_steer_rad=steer, ctrl_state=ctrl_state)
