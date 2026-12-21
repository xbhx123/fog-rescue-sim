"""Zero-ground-truth 9-state Vision + 50 Hz IMU + ToF mission planner for optimal full-lap completion."""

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

    Design principles:
      1) Exact 50 Hz IMU/encoder integration via `on_telem(tm)` on every packet.
      2) `near` + `mid` scanlines ONLY for steering (prevents cutting inside R=0.30m corners);
         `far` / `curvature_preview` ONLY for predictive corner braking.
      3) Speed-adaptive steering gain + high-pass gyro damping (rock-steady straights, sharp curves).
      4) Barrier-bounded exact-bearing ToF fog slalom (clears both cylinders AND stays inside y<=2.40m).
      5) Tight R≈0.284m inner-branch entry & north-edge parking corridor for full-OBB-inside-bay parking.
    """

    # Tier 2.5 peak safe zero-defect competition pace
    SPEED_PROFILE: dict[str, float] = {
        "v_crosswalk": 0.22,
        "yield_clear_s": 0.30,
        "v_pre_fog_straight": 0.60,
        "v_pre_fog_corner": 0.32,
        "v_fog": 0.40,
        "v_outer_straight": 0.72,
        "v_outer_corner": 0.33,
        "v_inner_branch": 0.28,
        "v_inner_lower_straight": 0.52,
        "v_inner_corner": 0.34,
        "v_vertical_ab": 0.38,
        "v_corridor": 0.34,
        "v_bay_arc": 0.21,
        "v_bay_straight": 0.18,
    }

    # Turn-in odometer offsets along westbound parking corridor (from x≈1.94m, R≈0.282m at 34.0° steer)
    BAY_TURN_DIST_M = {
        "3": 0.055,
        "2": 0.290,
        "4": 0.555,
        "1": 0.805,
    }

    # Exact 15-beam ToF angles in radians: index 0 = -28 deg (right/south), index 14 = +28 deg (left/north)
    TOF_ANGLES_RAD = [math.radians(-28.0 + 4.0 * i) for i in range(15)]

    def __init__(self, target_bay: str = "4", max_steer_deg: float = 34.0) -> None:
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
        self._post_fog_entry_dist = 0.0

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
                self._last_tick = telem.tick_ms
                return
        self._last_tick = telem.tick_ms

    def _near_mid_error(self, perc: PerceptionResult) -> float:
        """Steering error from near+mid scanlines ONLY (no far-band corner cutting)."""
        if perc.near_valid and perc.mid_valid:
            return 0.68 * perc.near_lane_error + 0.32 * perc.mid_lane_error
        if perc.near_valid:
            return perc.near_lane_error
        if perc.mid_valid:
            return perc.mid_lane_error
        return perc.lane_error

    def _adaptive_speed(
        self,
        v_straight: float,
        v_corner: float,
        perc: PerceptionResult,
        gyro: float,
    ) -> float:
        """Use far lookahead + curvature preview + gyro ONLY for predictive corner braking."""
        far_e = abs(perc.far_lane_error) if perc.far_valid else 0.0
        turn_demand = max(
            far_e,
            abs(perc.curvature_preview) * 0.9,
            abs(perc.lane_error),
            abs(gyro) * 0.22,
        )
        t = _clamp((turn_demand - 0.06) / (0.18 - 0.06), 0.0, 1.0)
        return v_straight + (v_corner - v_straight) * t

    def _steer_hp_damped(
        self,
        err: float,
        gyro: float,
        wheel_v: float,
        kp: float = 1.45,
        kd_hp: float = 0.22,
    ) -> float:
        """Speed-adaptive proportional steering with high-pass gyro damping."""
        self._filtered_err = 0.55 * self._filtered_err + 0.45 * err
        gyro_hp = gyro - self._gyro_lpf
        gain_scale = (0.26 / max(0.26, abs(wheel_v))) ** 0.45
        steer = kp * gain_scale * self._filtered_err - kd_hp * gyro_hp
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

    def _fog_barrier_desired_yaw(self) -> float:
        """Compute fog slalom heading bounded smoothly so front bumper stays inside y <= 2.40 m."""
        lat_err = self._fog_lat_target_m - self._fog_lat_m
        max_north_yaw = _clamp((0.068 - self._fog_lat_m) * 230.0, 2.0, 16.5)
        return self._fog_yaw_ref + _clamp(lat_err * 260.0, -24.0, max_north_yaw)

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

        sp = self.SPEED_PROFILE
        gyro = telem.yaw_rate_rad_s
        wheel_v = telem.wheel_v_mps
        v_cmd = 0.0
        steer_cmd = 0.0

        if self.state == "APPROACH_CROSSWALK":
            v_cmd = sp["v_crosswalk"]
            steer_cmd = (
                self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.10)
                if perc.lane_valid
                else self._heading_steer(0.0, gyro)
            )
            if (perc.ped_detected and perc.ped_cx > 0.16) or perc.tof_min_m < 0.46:
                self.state = "YIELD_PEDESTRIAN"
                self._yield_clear_s = 0.0
                v_cmd = 0.0

        elif self.state == "YIELD_PEDESTRIAN":
            v_cmd = 0.0
            steer_cmd = 0.0
            ped_clear = (not perc.ped_detected or perc.ped_cx < 0.14) and perc.tof_center_m > 0.55
            if ped_clear:
                self._yield_clear_s += dt_s
                if self._yield_clear_s >= sp["yield_clear_s"]:
                    self.state = "OUTER_LOOP_PRE_FOG"
            else:
                self._yield_clear_s = 0.0

        elif self.state == "OUTER_LOOP_PRE_FOG":
            v_cmd = self._adaptive_speed(sp["v_pre_fog_straight"], sp["v_pre_fog_corner"], perc, gyro)
            if perc.lane_valid:
                if self.dist_m < 1.02:
                    # Stay firmly on west outer straight past the y=1.72 T-junction mouth
                    left_err = 0.16 - perc.road_left_edge
                    steer_cmd = self._heading_steer(0.0, gyro, gain=0.04) + _clamp(left_err * 0.45, -0.18, 0.18)
                elif self.yaw_deg > -78.0:
                    # Track outer LEFT edge around NW corner using near+mid only
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.15 - nl
                    steer_cmd = self._steer_hp_damped(left_err, gyro, wheel_v, kp=1.45, kd_hp=0.20)
                else:
                    steer_cmd = self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.35)
            else:
                steer_cmd = self._heading_steer(-90.0, gyro)

            if self.yaw_deg < -76.0 and (perc.in_fog or perc.tof_min_m < 0.75):
                self.state = "FOG_TOF_SLALOM"
                self._fog_yaw_ref = -90.0
                self._fog_entry_dist = self.dist_m
                self._fog_lat_m = 0.0
                self._fog_lat_target_m = -0.100  # proactively clear north fog cylinder immediately
                self._fog_obs1_seen = False
                self._fog_obs2_seen = False

        elif self.state == "FOG_TOF_SLALOM":
            v_cmd = sp["v_fog"]
            fog_d = self.dist_m - self._fog_entry_dist

            # Exact-bearing obstacle projection in fog-straight-aligned IMU frame
            nearest_north = 9.99
            nearest_south = 9.99
            heading_rel = math.radians(self.yaw_deg - self._fog_yaw_ref)
            if len(telem.tof_ranges_m) == 15:
                for i, r in enumerate(telem.tof_ranges_m):
                    if r < 1.05:
                        beam_world = heading_rel + self.TOF_ANGLES_RAD[i]
                        obs_dx = r * math.cos(beam_world)
                        obs_lat_world = self._fog_lat_m + r * math.sin(beam_world)
                        if obs_dx > 0.0:
                            if obs_lat_world >= 0.0:
                                nearest_north = min(nearest_north, obs_dx)
                            else:
                                nearest_south = min(nearest_south, obs_dx)

            # Clear north cylinder 1 (south lane -0.100), then weave north (+0.068) with barrier-bounded heading
            if fog_d >= 0.68 and nearest_south < 0.90:
                self._fog_obs2_seen = True
                self._fog_lat_target_m = 0.068
            elif nearest_north < 0.90 and not self._fog_obs2_seen:
                self._fog_obs1_seen = True
                self._fog_lat_target_m = -0.100
            elif self._fog_obs2_seen and fog_d >= 1.54:
                self._fog_lat_target_m = 0.000

            desired_yaw = self._fog_barrier_desired_yaw()
            steer_cmd = self._heading_steer(desired_yaw, gyro, gain=0.058, kd_hp=0.14)

            if not perc.in_fog and fog_d > 1.62:
                self.state = "OUTER_LOOP_POST_FOG"
                self._post_fog_entry_dist = self.dist_m
                self._filtered_err = 0.0

        elif self.state == "OUTER_LOOP_POST_FOG":
            if perc.red_sign_seen and -295.0 <= self.yaw_deg <= -230.0:
                self._red_sign_recorded = True

            v_cmd = self._adaptive_speed(sp["v_outer_straight"], sp["v_outer_corner"], perc, gyro)

            if perc.lane_valid:
                nm_err = self._near_mid_error(perc)
                if self.yaw_deg <= -266.0:
                    # Bottom straight (westbound): gentle wide-south apex setup (y≈0.15-0.16m)
                    # so the R≈0.282m semicircle onto inner_loop_u stays 100% inside y<=0.80m!
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.25 - nl
                    blend_err = 0.58 * left_err + 0.42 * nm_err
                    steer_cmd = self._steer_hp_damped(blend_err, gyro, wheel_v, kp=1.50, kd_hp=0.20)
                else:
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.14 - nl
                    blend_err = 0.25 * left_err + 0.75 * nm_err
                    steer_cmd = self._steer_hp_damped(blend_err, gyro, wheel_v, kp=1.48, kd_hp=0.20)
            else:
                steer_cmd = -0.36

            # Enter inner lower branch via one continuous R≈0.282m semicircle right from SW arc entry;
            # post_fog odometer guard prevents SE-corner overshoot from firing early.
            if self.yaw_deg <= -275.0 and (self.dist_m - self._post_fog_entry_dist) > 4.40:
                self.state = "ENTER_INNER_BRANCH"

        elif self.state == "ENTER_INNER_BRANCH":
            v_cmd = sp["v_inner_branch"]
            steer_cmd = -self.max_steer_rad  # crisp CW R≈0.282m semicircle onto inner lower branch
            if self.yaw_deg <= -450.0:
                self.state = "INNER_LOWER_AND_AB"
                self._inner_phase = "lower"
                self._vab_commit_turn = False
                self._filtered_err = 0.0

        elif self.state == "INNER_LOWER_AND_AB":
            if self._inner_phase == "lower":
                v_cmd = self._adaptive_speed(sp["v_inner_lower_straight"], sp["v_inner_corner"], perc, gyro)
                if perc.lane_valid:
                    steer_cmd = self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.55, kd_hp=0.20)
                else:
                    steer_cmd = 0.30
                if self.yaw_deg >= -438.0 and perc.far_valid and perc.far_lane_error > 0.08:
                    self._inner_phase = "vertical_ab"
                if self.yaw_deg >= -426.0:
                    self._inner_phase = "vertical_ab"
            elif self._inner_phase == "vertical_ab":
                v_cmd = sp["v_vertical_ab"]
                # Commit smoothly to R≈0.284m left turn onto westbound parking corridor
                # once aligned past A/B bays (yaw climbs to -353° right at y≈1.42m corner entry)
                if self.yaw_deg >= -353.0:
                    self._vab_commit_turn = True
                if self._vab_commit_turn:
                    steer_cmd = self.max_steer_rad
                elif perc.lane_valid:
                    # Tightly hug LEFT (west) white-to-blue edge to stay on x=2.22 & ignore A/B right bays
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.08 - nl
                    steer_cmd = self._steer_hp_damped(left_err, gyro, wheel_v, kp=1.95, kd_hp=0.18)
                    if self.yaw_deg < -375.0 and nl < 0.04:
                        steer_cmd = max(steer_cmd, 0.38)
                else:
                    steer_cmd = 0.38
                if self.yaw_deg >= -274.0:
                    self.state = "PARKING_CORRIDOR"
                    self._vab_commit_turn = False
                    self._corridor_entry_dist = self.dist_m
                    self._corridor_signs_seen = 0
                    self._sign_high = False
                    self._filtered_err = 0.0

        elif self.state == "PARKING_CORRIDOR":
            v_cmd = sp["v_corridor"]
            if perc.lane_valid:
                # Heading west: moving north (right) decreases road_right_edge toward 0.42 (y≈1.78-1.80m)
                nr = perc.near_right_edge if perc.near_valid else perc.road_right_edge
                right_err = 0.42 - nr
                steer_cmd = _clamp(
                    right_err * 1.15 + self._heading_steer(-270.0, gyro, 0.036, 0.12),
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
            target_d = self.BAY_TURN_DIST_M.get(self.target_bay, 0.55)
            if corr_d >= target_d:
                self.state = "TURN_INTO_BAY"
                self._turn_bay_start_yaw = self.yaw_deg
                self._turn_bay_phase = "arc"

        elif self.state == "TURN_INTO_BAY":
            if self._turn_bay_phase == "arc":
                v_cmd = sp["v_bay_arc"]
                steer_cmd = self.max_steer_rad  # CCW crisp left turn West -> South (R≈0.282m)
                if self.yaw_deg >= -186.5:
                    self.state = "PARKED_DWELL"
                    self._dwell_elapsed_s = 0.0
            else:
                v_cmd = sp["v_bay_straight"]
                bay_vis = (perc.near_lane_error * 0.40) if perc.near_valid else 0.0
                steer_cmd = _clamp(
                    self._heading_steer(-180.0, gyro, gain=0.045, kd_hp=0.12) + bay_vis,
                    -0.30,
                    0.30,
                )
                if (self.dist_m - self._bay_straight_start_dist) >= 0.002:
                    self.state = "PARKED_DWELL"
                    self._dwell_elapsed_s = 0.0

        elif self.state == "PARKED_DWELL":
            v_cmd = 0.0
            steer_cmd = 0.0
            self._dwell_elapsed_s += dt_s

        return CmdMsg(target_v_mps=v_cmd, target_steer_rad=steer_cmd, algo_fps_x10=fps_x10)
