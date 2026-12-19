"""Zero-ground-truth 9-state Vision + IMU + ToF mission planner for fog-rescue-sim."""

from __future__ import annotations

import math

from embedded.algo_linux.perception import PerceptionResult
from embedded.algo_linux.proto import CmdMsg, TelemMsg


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


class MissionPlanner:
    """Backward-compatible reactive ToF planner (used with --perception baseline)."""

    def __init__(self, cruise_v_mps: float = 0.36, max_steer_deg: float = 28.0) -> None:
        self.cruise_v_mps = cruise_v_mps
        self.max_steer_rad = math.radians(max_steer_deg)
        self.state = "REACTIVE_TOF"
        self.yaw_deg = 0.0
        self.dist_m = 0.0

    def compute(
        self,
        perc: PerceptionResult,
        telem: TelemMsg | None,
        dt_s: float = 0.033,
        fps_x10: int = 300,
    ) -> CmdMsg:
        if telem is None:
            return CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=fps_x10)
        self.yaw_deg += math.degrees(telem.yaw_rate_rad_s) * dt_s
        self.dist_m += abs(telem.wheel_v_mps) * dt_s

        target_v = self.cruise_v_mps
        target_steer = _clamp(perc.lane_error * 0.45, -self.max_steer_rad, self.max_steer_rad)
        if perc.tof_center_m < 0.24:
            target_v = 0.14
            target_steer = 0.42 if perc.tof_left_m >= perc.tof_right_m else -0.42
        elif perc.tof_min_m < 0.50:
            target_v = min(target_v, 0.26)
            bias = (perc.tof_left_m - perc.tof_right_m) * 0.55
            target_steer = _clamp(target_steer + bias, -self.max_steer_rad, self.max_steer_rad)

        return CmdMsg(target_v_mps=target_v, target_steer_rad=target_steer, algo_fps_x10=fps_x10)


class AutonomousMissionPlanner:
    """9-state sensor-fusion planner (strictly ZERO ground-truth pose).

    Key Sim-to-Real design (tuned for delayed low-FPS vision + 50 Hz IMU gyro):
      - Low proportional vision gain + high-rate IMU yaw-rate damping (k_d * gyro)
        eliminates phase-lag oscillation even when camera FPS drops to ~4 fps.
      - Fog slalom holds IMU reference heading while weaving around ToF cylinders.
      - Strict zero ground-truth bypass.
    """

    BAY_TURN_DIST_M = {
        "3": 0.24,
        "2": 0.49,
        "4": 0.74,
        "1": 0.99,
    }

    def __init__(self, target_bay: str = "4", max_steer_deg: float = 31.0) -> None:
        self.target_bay = str(target_bay)
        self.max_steer_rad = math.radians(max_steer_deg)
        self.reset()

    def reset(self) -> None:
        self.state = "APPROACH_CROSSWALK"
        self.yaw_deg = 0.0
        self.dist_m = 0.0
        self.last_telem_tick: int | None = None

        self._yield_clear_s = 0.0
        self._fog_yaw_ref = -90.0
        self._fog_entry_dist = 0.0
        self._fog_lat_m = 0.0
        self._fog_lat_target_m = 0.0
        self._fog_obs1_seen = False
        self._fog_obs2_seen = False
        self._red_sign_recorded = False

        self._inner_phase = "lower"
        self._corridor_entry_dist = 0.0
        self._corridor_signs_seen = 0
        self._sign_high = False
        self._turn_bay_start_yaw = -270.0
        self._turn_bay_phase = "arc"
        self._bay_straight_start_dist = 0.0
        self._dwell_elapsed_s = 0.0
        self._filtered_lane_err = 0.0

    def _lane_pd_steer(
        self,
        lane_error: float,
        yaw_rate_rad_s: float,
        kp: float = 0.92,
        kd_gyro: float = 0.26,
    ) -> float:
        """Vision proportional steering damped by 50 Hz IMU gyro (kills lag oscillation)."""
        self._filtered_lane_err = 0.60 * self._filtered_lane_err + 0.40 * lane_error
        steer = kp * self._filtered_lane_err - kd_gyro * yaw_rate_rad_s
        return _clamp(steer, -self.max_steer_rad, self.max_steer_rad)

    def _heading_steer(
        self,
        target_yaw_deg: float,
        yaw_rate_rad_s: float = 0.0,
        gain: float = 0.042,
        kd_gyro: float = 0.14,
    ) -> float:
        err_deg = target_yaw_deg - self.yaw_deg
        return _clamp(err_deg * gain - kd_gyro * yaw_rate_rad_s, -self.max_steer_rad, self.max_steer_rad)

    def compute(
        self,
        perc: PerceptionResult,
        telem: TelemMsg | None,
        dt_s: float = 0.033,
        fps_x10: int = 300,
    ) -> CmdMsg:
        if telem is None:
            return CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=fps_x10)

        if self.last_telem_tick is not None:
            dt_tick = (telem.tick_ms - self.last_telem_tick) / 1000.0
            dt = dt_tick if (0.001 <= dt_tick <= 0.25) else dt_s
        else:
            dt = dt_s
        self.last_telem_tick = telem.tick_ms

        self.yaw_deg += math.degrees(telem.yaw_rate_rad_s) * dt
        self.dist_m += abs(telem.wheel_v_mps) * dt
        gyro = telem.yaw_rate_rad_s

        v_cmd = 0.0
        steer_cmd = 0.0

        if self.state == "FOG_TOF_SLALOM":
            rel_rad = math.radians(self.yaw_deg - self._fog_yaw_ref)
            self._fog_lat_m += telem.wheel_v_mps * math.sin(rel_rad) * dt

        if self.state == "APPROACH_CROSSWALK":
            v_cmd = 0.22
            steer_cmd = (
                self._lane_pd_steer(perc.lane_error, gyro, kp=0.85, kd_gyro=0.22)
                if perc.lane_valid
                else self._heading_steer(0.0, gyro)
            )
            if (perc.ped_detected and perc.ped_cx > 0.22) or perc.tof_center_m < 0.48:
                self.state = "YIELD_PEDESTRIAN"
                self._yield_clear_s = 0.0
                v_cmd = 0.0

        elif self.state == "YIELD_PEDESTRIAN":
            v_cmd = 0.0
            steer_cmd = 0.0
            ped_clear = (not perc.ped_detected or perc.ped_cx < 0.16) and perc.tof_center_m > 0.55
            if ped_clear:
                self._yield_clear_s += dt
                if self._yield_clear_s >= 0.25:
                    self.state = "OUTER_LOOP_PRE_FOG"
            else:
                self._yield_clear_s = 0.0

        elif self.state == "OUTER_LOOP_PRE_FOG":
            v_cmd = 0.22
            if perc.lane_valid:
                # Track LEFT (outer north/west) white-to-blue edge to ignore the right-side
                # parking-corridor T-junction at y=1.72 before reaching the top fog straight.
                if self.yaw_deg > -68.0:
                    left_err = 0.16 - perc.road_left_edge
                    steer_cmd = _clamp(left_err * 1.15 - 0.26 * gyro, -self.max_steer_rad, self.max_steer_rad)
                else:
                    steer_cmd = self._lane_pd_steer(perc.lane_error, gyro, kp=1.05, kd_gyro=0.24)
            else:
                steer_cmd = self._heading_steer(-90.0, gyro)
            if self.yaw_deg < -62.0 and (perc.in_fog or perc.tof_min_m < 0.85):
                self.state = "FOG_TOF_SLALOM"
                self._fog_yaw_ref = -90.0
                self._fog_entry_dist = self.dist_m
                self._fog_lat_m = 0.0
                self._fog_lat_target_m = -0.02
                self._fog_obs1_seen = False
                self._fog_obs2_seen = False

        elif self.state == "FOG_TOF_SLALOM":
            v_cmd = 0.20
            fog_d = self.dist_m - self._fog_entry_dist
            tof_right = min(telem.tof_ranges_m[0:7]) if len(telem.tof_ranges_m) == 15 else 1.2
            tof_left = min(telem.tof_ranges_m[8:15]) if len(telem.tof_ranges_m) == 15 else 1.2

            # Smooth proactive S-curve slalom inside fog straight
            if tof_left < 0.85 and not self._fog_obs2_seen:
                self._fog_obs1_seen = True
                self._fog_lat_target_m = -0.115  # weave south past north cylinder
            elif self._fog_obs1_seen and (tof_right < 0.72 or fog_d > 0.58) and fog_d < 1.15:
                self._fog_obs2_seen = True
                self._fog_lat_target_m = 0.045   # weave north past south cylinder
            elif fog_d >= 1.15:
                self._fog_lat_target_m = -0.01   # recenter for exit

            lat_err = self._fog_lat_target_m - self._fog_lat_m
            desired_yaw = self._fog_yaw_ref + _clamp(lat_err * 280.0, -24.0, 24.0)
            steer_cmd = self._heading_steer(desired_yaw, gyro, gain=0.048, kd_gyro=0.16)

            if fog_d > 1.38 and not perc.in_fog:
                self.state = "OUTER_LOOP_POST_FOG"
                self._filtered_lane_err = 0.0

        elif self.state == "OUTER_LOOP_POST_FOG":
            v_cmd = 0.22
            if perc.red_sign_seen and -295.0 <= self.yaw_deg <= -230.0:
                self._red_sign_recorded = True
            if perc.lane_valid:
                # Track outer LEFT edge on outer clockwise loop so T-junctions/bays never lure us inward
                left_err = 0.16 - perc.road_left_edge
                center_err = perc.lane_error
                blend_err = 0.65 * left_err + 0.35 * center_err
                steer_cmd = self._lane_pd_steer(blend_err, gyro, kp=1.18, kd_gyro=0.28)
            else:
                # Gentle CW recovery when losing sight of white road on outer curve
                steer_cmd = -0.34

            # Inner branch T-junction on left straight heading north
            if self.yaw_deg <= -335.0 and perc.right_open:
                self.state = "ENTER_INNER_BRANCH"

        elif self.state == "ENTER_INNER_BRANCH":
            v_cmd = 0.20
            steer_cmd = -math.radians(28.0)
            if self.yaw_deg <= -435.0:
                self.state = "INNER_LOWER_AND_AB"
                self._inner_phase = "lower"
                self._filtered_lane_err = 0.0

        elif self.state == "INNER_LOWER_AND_AB":
            v_cmd = 0.22
            if self._inner_phase == "lower":
                if perc.lane_valid:
                    steer_cmd = self._lane_pd_steer(perc.lane_error, gyro, kp=0.95, kd_gyro=0.26)
                else:
                    # Hold eastbound heading (-450 deg) with gentle left bias near curve instead of -360
                    steer_cmd = self._heading_steer(-445.0, gyro, gain=0.04, kd_gyro=0.14)
                if self.yaw_deg >= -418.0:
                    self._inner_phase = "vertical_ab"
            elif self._inner_phase == "vertical_ab":
                if perc.lane_valid:
                    left_err = 0.14 - perc.road_left_edge
                    steer_cmd = _clamp(left_err * 1.15 - 0.25 * gyro, -self.max_steer_rad, self.max_steer_rad)
                else:
                    steer_cmd = self._heading_steer(-360.0, gyro)
                if self.yaw_deg >= -332.0:
                    self._inner_phase = "turn_corridor"
            else:
                if perc.lane_valid:
                    steer_cmd = self._lane_pd_steer(perc.lane_error, gyro, kp=1.02, kd_gyro=0.26)
                else:
                    steer_cmd = self._heading_steer(-270.0, gyro)
                if self.yaw_deg >= -285.0:
                    self.state = "PARKING_CORRIDOR"
                    self._corridor_entry_dist = self.dist_m
                    self._corridor_signs_seen = 0
                    self._sign_high = False

        elif self.state == "PARKING_CORRIDOR":
            v_cmd = 0.18
            if perc.lane_valid:
                right_err = 0.84 - perc.road_right_edge
                steer_cmd = _clamp(
                    right_err * 1.05 + self._heading_steer(-270.0, gyro, 0.025, 0.15),
                    -0.42,
                    0.42,
                )
            else:
                steer_cmd = self._heading_steer(-270.0, gyro)

            if perc.bay_sign_right and not self._sign_high:
                self._sign_high = True
                self._corridor_signs_seen += 1
            elif not perc.bay_sign_right and self._sign_high:
                self._sign_high = False

            corr_d = self.dist_m - self._corridor_entry_dist
            target_d = self.BAY_TURN_DIST_M.get(self.target_bay, 0.74)
            if corr_d >= target_d:
                self.state = "TURN_INTO_BAY"
                self._turn_bay_start_yaw = self.yaw_deg
                self._turn_bay_phase = "arc"

        elif self.state == "TURN_INTO_BAY":
            if self._turn_bay_phase == "arc":
                v_cmd = 0.18
                steer_cmd = math.radians(30.0)
                if (self.yaw_deg - self._turn_bay_start_yaw) >= 82.0:
                    self._turn_bay_phase = "straight"
                    self._bay_straight_start_dist = self.dist_m
            else:
                v_cmd = 0.14
                steer_cmd = self._heading_steer(-180.0, gyro, 0.04, 0.12)
                if (self.dist_m - self._bay_straight_start_dist) >= 0.16:
                    self.state = "PARKED_DWELL"
                    self._dwell_elapsed_s = 0.0

        elif self.state == "PARKED_DWELL":
            v_cmd = 0.0
            steer_cmd = 0.0
            self._dwell_elapsed_s += dt

        return CmdMsg(target_v_mps=v_cmd, target_steer_rad=steer_cmd, algo_fps_x10=fps_x10)
