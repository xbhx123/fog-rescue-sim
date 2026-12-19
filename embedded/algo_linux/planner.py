"""Zero-ground-truth 9-state Vision + 50 Hz IMU + ToF mission planner for full lap completion."""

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
        self._last_tick: int | None = None

    def on_telem(self, telem: TelemMsg) -> None:
        if self._last_tick is not None:
            dt = (telem.tick_ms - self._last_tick) / 1000.0
            if 0.001 <= dt <= 0.25:
                self.yaw_deg += math.degrees(telem.yaw_rate_rad_s) * dt
                self.dist_m += abs(telem.wheel_v_mps) * dt
        self._last_tick = telem.tick_ms

    def compute(
        self,
        perc: PerceptionResult,
        telem: TelemMsg | None,
        dt_s: float = 0.033,
        fps_x10: int = 300,
    ) -> CmdMsg:
        del dt_s
        if telem is None:
            return CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=fps_x10)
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

    Key upgrades:
      1) Exact 50 Hz IMU/odometry integration via `on_telem(tm)` on every packet.
      2) High-pass gyro damping (damps oscillation WITHOUT braking steady-state R=0.30m turns).
      3) Dual-scanline lookahead vision (anticipates corners early, stays centered on straights).
      4) Exact-bearing ToF fog slalom (`obs_lat = r * sin(beam_ang)`).
      5) Calibrated westbound corridor edge-tracking + 90-deg left turn into target bay.
    """

    BAY_TURN_DIST_M = {
        "3": 0.09,
        "2": 0.34,
        "4": 0.59,
        "1": 0.84,
    }

    # Exact 15-beam ToF angles in radians: index 0 = -28 deg (right/south), index 14 = +28 deg (left/north)
    TOF_ANGLES_RAD = [math.radians(-28.0 + 4.0 * i) for i in range(15)]

    def __init__(self, target_bay: str = "4", max_steer_deg: float = 31.5) -> None:
        self.target_bay = str(target_bay)
        self.max_steer_rad = math.radians(max_steer_deg)
        self.reset()

    def reset(self) -> None:
        self.state = "APPROACH_CROSSWALK"
        self.yaw_deg = 0.0
        self.dist_m = 0.0
        self._last_tick: int | None = None
        self._gyro_lpf = 0.0
        self._prev_err = 0.0

        self._yield_clear_s = 0.0
        self._fog_yaw_ref = -90.0
        self._fog_entry_dist = 0.0
        self._fog_lat_m = 0.0
        self._fog_lat_target_m = 0.0
        self._fog_obs1_seen = False
        self._fog_obs2_seen = False
        self._red_sign_recorded = False

        self._inner_phase = "lower"
        self._vab_commit_turn = False
        self._corridor_entry_dist = 0.0
        self._corridor_signs_seen = 0
        self._sign_high = False
        self._turn_bay_start_yaw = -270.0
        self._turn_bay_phase = "arc"
        self._bay_straight_start_dist = 0.0
        self._dwell_elapsed_s = 0.0
        self._filtered_err = 0.0

    def on_telem(self, telem: TelemMsg) -> None:
        """Integrate IMU gyro and wheel encoder on EVERY 50 Hz telemetry packet (sim-time synced)."""
        if self._last_tick is not None:
            dt = (telem.tick_ms - self._last_tick) / 1000.0
            if 0.001 <= dt <= 0.25:
                self.yaw_deg += math.degrees(telem.yaw_rate_rad_s) * dt
                self.dist_m += abs(telem.wheel_v_mps) * dt
                if self.state == "FOG_TOF_SLALOM":
                    rel_rad = math.radians(self.yaw_deg - self._fog_yaw_ref)
                    self._fog_lat_m += telem.wheel_v_mps * math.sin(rel_rad) * dt
                self._gyro_lpf = 0.85 * self._gyro_lpf + 0.15 * telem.yaw_rate_rad_s
            elif dt < 0.0:
                # Simulation reset jumped tick_ms backwards
                self._last_tick = telem.tick_ms
                return
        self._last_tick = telem.tick_ms

    def _steer_hp_damped(
        self,
        err: float,
        gyro: float,
        kp: float = 1.45,
        kd_hp: float = 0.22,
    ) -> float:
        """Proportional steering with high-pass gyro damping (full authority on steady curves)."""
        self._filtered_err = 0.55 * self._filtered_err + 0.45 * err
        gyro_hp = gyro - self._gyro_lpf
        steer = kp * self._filtered_err - kd_hp * gyro_hp
        return _clamp(steer, -self.max_steer_rad, self.max_steer_rad)

    def _heading_steer(
        self,
        target_yaw_deg: float,
        gyro: float,
        gain: float = 0.045,
        kd_hp: float = 0.14,
    ) -> float:
        err_deg = target_yaw_deg - self.yaw_deg
        gyro_hp = gyro - self._gyro_lpf
        return _clamp(err_deg * gain - kd_hp * gyro_hp, -self.max_steer_rad, self.max_steer_rad)

    def compute(
        self,
        perc: PerceptionResult,
        telem: TelemMsg | None,
        dt_s: float = 0.033,
        fps_x10: int = 300,
    ) -> CmdMsg:
        if telem is None:
            return CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=fps_x10)

        # Fallback if caller (e.g. unit test) didn't invoke on_telem()
        if self._last_tick is None or telem.tick_ms != self._last_tick:
            self.on_telem(telem)

        gyro = telem.yaw_rate_rad_s
        v_cmd = 0.0
        steer_cmd = 0.0

        if self.state == "APPROACH_CROSSWALK":
            v_cmd = 0.24
            steer_cmd = (
                self._steer_hp_damped(perc.lane_error, gyro, kp=1.10)
                if perc.lane_valid
                else self._heading_steer(0.0, gyro)
            )
            if (perc.ped_detected and perc.ped_cx > 0.20) or perc.tof_center_m < 0.48:
                self.state = "YIELD_PEDESTRIAN"
                self._yield_clear_s = 0.0
                v_cmd = 0.0

        elif self.state == "YIELD_PEDESTRIAN":
            v_cmd = 0.0
            steer_cmd = 0.0
            ped_clear = (not perc.ped_detected or perc.ped_cx < 0.16) and perc.tof_center_m > 0.55
            if ped_clear:
                self._yield_clear_s += dt_s
                if self._yield_clear_s >= 0.25:
                    self.state = "OUTER_LOOP_PRE_FOG"
            else:
                self._yield_clear_s = 0.0

        elif self.state == "OUTER_LOOP_PRE_FOG":
            v_cmd = 0.24
            if perc.lane_valid:
                if self.dist_m < 1.02:
                    # Stay firmly on west outer straight past the y=1.72 T-junction mouth
                    left_err = 0.16 - perc.road_left_edge
                    steer_cmd = self._heading_steer(0.0, gyro, gain=0.04) + _clamp(left_err * 0.45, -0.18, 0.18)
                elif self.yaw_deg > -78.0:
                    # Track outer LEFT edge around NW corner
                    left_err = 0.15 - perc.road_left_edge
                    steer_cmd = self._steer_hp_damped(left_err, gyro, kp=1.45)
                else:
                    steer_cmd = self._steer_hp_damped(perc.lane_error, gyro, kp=1.30)
            else:
                steer_cmd = self._heading_steer(-90.0, gyro)

            if self.yaw_deg < -76.0 and (perc.in_fog or perc.tof_min_m < 0.75):
                self.state = "FOG_TOF_SLALOM"
                self._fog_yaw_ref = -90.0
                self._fog_entry_dist = self.dist_m
                self._fog_lat_m = 0.0
                self._fog_lat_target_m = -0.095  # proactively clear north fog cylinder immediately
                self._fog_obs1_seen = False
                self._fog_obs2_seen = False

        elif self.state == "FOG_TOF_SLALOM":
            v_cmd = 0.22
            fog_d = self.dist_m - self._fog_entry_dist

            # Exact-bearing lateral obstacle detection in fog-straight-aligned IMU frame
            nearest_north = 9.99
            nearest_south = 9.99
            heading_rel = math.radians(self.yaw_deg - self._fog_yaw_ref)
            if len(telem.tof_ranges_m) == 15:
                for i, r in enumerate(telem.tof_ranges_m):
                    if r < 0.85:
                        obs_lat_world = self._fog_lat_m + r * math.sin(heading_rel + self.TOF_ANGLES_RAD[i])
                        if obs_lat_world >= 0.0:
                            nearest_north = min(nearest_north, r)
                        else:
                            nearest_south = min(nearest_south, r)

            # Clear north cylinder 1 (south lane -0.105) until abeam it (fog_d >= 0.72),
            # then weave north (+0.100 relative to entry y≈2.17 -> y≈2.27) with bounded heading
            # so front bumper stays strictly inside y<=2.40m yellow border while clearing cylinder 2.
            if fog_d >= 0.72 and nearest_south < 0.85:
                self._fog_obs2_seen = True
                self._fog_lat_target_m = 0.100
            elif nearest_north < 0.85 and not self._fog_obs2_seen:
                self._fog_obs1_seen = True
                self._fog_lat_target_m = -0.105
            elif self._fog_obs2_seen and fog_d >= 1.58:
                self._fog_lat_target_m = 0.000

            lat_err = self._fog_lat_target_m - self._fog_lat_m
            desired_yaw = self._fog_yaw_ref + _clamp(lat_err * 220.0, -26.0, 22.0)
            steer_cmd = self._heading_steer(desired_yaw, gyro, gain=0.056, kd_hp=0.14)

            if not perc.in_fog and fog_d > 1.62:
                self.state = "OUTER_LOOP_POST_FOG"
                self._filtered_err = 0.0

        elif self.state == "OUTER_LOOP_POST_FOG":
            v_cmd = 0.24
            if perc.red_sign_seen and -295.0 <= self.yaw_deg <= -230.0:
                self._red_sign_recorded = True
            if perc.lane_valid:
                # Favor near scanline so sharp R=0.30m outer curves don't cut inside early
                near_or_center = perc.near_lane_error if perc.near_valid else perc.lane_error
                far_or_center = perc.far_lane_error if perc.far_valid else near_or_center
                lane_mix = 0.72 * near_or_center + 0.28 * far_or_center
                left_err = 0.14 - (perc.near_left_edge if perc.near_valid else perc.road_left_edge)
                blend_err = 0.35 * left_err + 0.65 * lane_mix
                steer_cmd = self._steer_hp_damped(blend_err, gyro, kp=1.48, kd_hp=0.22)
            else:
                steer_cmd = -0.34

            # Enter inner lower branch right after SW curve exit (x=0.20, y≈0.48..0.55)
            if self.yaw_deg <= -345.0:
                self.state = "ENTER_INNER_BRANCH"

        elif self.state == "ENTER_INNER_BRANCH":
            v_cmd = 0.22
            steer_cmd = -math.radians(31.5)  # crisp CW right turn onto inner lower branch
            if self.yaw_deg <= -442.0:
                self.state = "INNER_LOWER_AND_AB"
                self._inner_phase = "lower"
                self._vab_commit_turn = False
                self._filtered_err = 0.0

        elif self.state == "INNER_LOWER_AND_AB":
            if self._inner_phase == "lower":
                v_cmd = 0.24
                if perc.lane_valid:
                    steer_cmd = self._steer_hp_damped(perc.lane_error, gyro, kp=1.55, kd_hp=0.20)
                else:
                    steer_cmd = 0.30
                if self.yaw_deg >= -440.0 and self.dist_m > 0.0:
                    # Wait until near the inner SE corner curve (approx 1.0m+ after inner branch entry)
                    if perc.far_valid and perc.far_lane_error > 0.08:
                        self._inner_phase = "vertical_ab"
                if self.yaw_deg >= -428.0:
                    self._inner_phase = "vertical_ab"
            elif self._inner_phase == "vertical_ab":
                v_cmd = 0.22
                # Commit smoothly to R=0.30m left turn onto westbound parking corridor
                # once aligned past A/B bays (yaw climbs to -354° right at y≈1.42m corner entry),
                # avoiding visual distraction from outer_loop straight ahead across the blue gap.
                if self.yaw_deg >= -354.0:
                    self._vab_commit_turn = True
                if self._vab_commit_turn:
                    steer_cmd = math.radians(31.5)
                elif perc.lane_valid:
                    # Tightly hug LEFT (west) white-to-blue edge to stay on x=2.22 & ignore A/B right bays
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.08 - nl
                    steer_cmd = self._steer_hp_damped(left_err, gyro, kp=1.95, kd_hp=0.18)
                    if self.yaw_deg < -375.0 and nl < 0.04:
                        steer_cmd = max(steer_cmd, 0.38)
                else:
                    steer_cmd = 0.38
                if self.yaw_deg >= -276.0:
                    self.state = "PARKING_CORRIDOR"
                    self._vab_commit_turn = False
                    self._corridor_entry_dist = self.dist_m
                    self._corridor_signs_seen = 0
                    self._sign_high = False
                    self._filtered_err = 0.0

        elif self.state == "PARKING_CORRIDOR":
            v_cmd = 0.20
            if perc.lane_valid:
                # Track RIGHT (north) edge slightly north (y ≈ 1.77-1.79 m) for clean left turn-in clearance
                right_err = 0.72 - perc.road_right_edge
                steer_cmd = _clamp(
                    right_err * 1.15 + self._heading_steer(-270.0, gyro, 0.032, 0.12),
                    -0.42,
                    0.42,
                )
            else:
                steer_cmd = self._heading_steer(-270.0, gyro)

            # Visual falling-edge pulse counter for bay signs (3 -> 2 -> 4 -> 1)
            if perc.bay_sign_right and not self._sign_high:
                self._sign_high = True
            elif not perc.bay_sign_right and self._sign_high:
                self._sign_high = False
                self._corridor_signs_seen += 1

            corr_d = self.dist_m - self._corridor_entry_dist
            target_d = self.BAY_TURN_DIST_M.get(self.target_bay, 0.59)
            if corr_d >= target_d:
                self.state = "TURN_INTO_BAY"
                self._turn_bay_start_yaw = self.yaw_deg
                self._turn_bay_phase = "arc"

        elif self.state == "TURN_INTO_BAY":
            if self._turn_bay_phase == "arc":
                v_cmd = 0.20
                steer_cmd = math.radians(31.5)  # CCW hard left turn West -> South
                if self.yaw_deg >= -184.0 or (self.yaw_deg - self._turn_bay_start_yaw) >= 86.0:
                    self._turn_bay_phase = "straight"
                    self._bay_straight_start_dist = self.dist_m
            else:
                v_cmd = 0.15
                steer_cmd = self._heading_steer(-180.0, gyro, gain=0.045, kd_hp=0.12)
                if (self.dist_m - self._bay_straight_start_dist) >= 0.09:
                    self.state = "PARKED_DWELL"
                    self._dwell_elapsed_s = 0.0

        elif self.state == "PARKED_DWELL":
            v_cmd = 0.0
            steer_cmd = 0.0
            self._dwell_elapsed_s += dt_s

        return CmdMsg(target_v_mps=v_cmd, target_steer_rad=steer_cmd, algo_fps_x10=fps_x10)
