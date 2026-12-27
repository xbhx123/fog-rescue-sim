"""Zero-ground-truth Vision v3 mission planner engineered for BoshiweiLong C1 (R_min = 0.4537 m).

Strictly consumes FPV pixels (`PerceptionResult`), 15-beam front-bumper ToF, and 50 Hz IMU/encoder
telemetry (`TelemMsg`). Zero ground-truth pose bypass.
"""

from __future__ import annotations

import math

from embedded.algo_linux.perception import PerceptionResult
from embedded.algo_linux.proto import CmdMsg, TelemMsg


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


class VisionV3MissionPlanner:
    """Closed-loop C1-kinematics mission planner (23.79 deg max steer, R_min = 0.4537 m)."""

    # BoshiweiLong C1 official geometry
    WHEELBASE_M = 0.200
    FRONT_EXTENT_M = 0.2507  # wheelbase (0.200) + front_overhang (0.0507)
    HALF_WIDTH_M = 0.0910    # 0.1820 / 2

    # Tunable speed profile
    SPEED_PROFILE: dict[str, float] = {
        "v_crosswalk": 0.24,
        "yield_clear_s": 0.30,
        "v_pre_fog_straight": 0.46,
        "v_pre_fog_corner": 0.26,
        "v_fog": 0.24,
        "v_outer_straight": 0.50,
        "v_outer_corner": 0.26,
        "v_kturn_fwd": 0.20,
        "v_kturn_rev": 0.18,
        "v_inner_lower_straight": 0.42,
        "v_inner_corner": 0.24,
        "v_vertical_ab": 0.30,
        "v_corridor": 0.24,
        "v_corridor_crawl": 0.14,
        "v_bay_arc_fwd": 0.16,
        "v_bay_arc_rev": 0.15,
    }

    YIELD_TRIGGER_PED_CX = 0.25
    YIELD_CLEAR_PED_CX = 0.21

    # NW corner (C1 R≈0.454 m): brake & initiate crisp right turn from (0.20, 1.72) -> (0.654, 2.174)
    CORNER_BRAKE_DIST_M = 0.72
    CORNER_ENTER_DIST_M = 0.88

    # 15-beam ToF angles in radians: index 0 = -28 deg (right/south), index 14 = +28 deg (left/north)
    TOF_ANGLES_RAD = [math.radians(-28.0 + 4.0 * i) for i in range(15)]

    # Fallback corridor west displacement from NE inner arc exit (x≈1.766) for slots 3,2,1,0
    # Forward 3-point start: x_start = cx + 0.300 -> (1.835, 1.585, 1.335, 1.085)
    # Reverse single-arc start: x_start = cx - 0.454 -> (1.081, 0.831, 0.581, 0.331)
    CORR_START_FWD_BY_ORDER = (-0.069, 0.181, 0.431, 0.681)
    CORR_START_REV_BY_ORDER = (0.685, 0.935, 1.185, 1.435)

    def __init__(self, target_bay: str = "4", max_steer_deg: float = 23.79) -> None:
        self.target_bay = str(target_bay)
        self.vision_v2 = True
        self.vision_v3 = True
        self.max_steer_rad = math.radians(max_steer_deg)
        self.reset()

    def reset(self) -> None:
        self.state = "APPROACH_CROSSWALK"
        self.yaw_deg = 0.0
        self.dist_m = 0.0
        self._last_tick: int | None = None
        self._last_compute_tick: int | None = None
        self._sim_clock_active = False
        self._gyro_lpf = 0.0
        self._filtered_err = 0.0
        self._phase_timer_s = 0.0

        self._yield_clear_s = 0.0
        self._nw_exit_dist: float | None = None

        # Fog slalom state (live ToF-adaptive with front lever-arm projection)
        self._fog_yaw_ref = -90.0
        self._fog_entry_dist = 0.0
        self._fog_optical_dist: float | None = None
        self._fog_lat_m = 0.0
        self._fog_lat_target_m = 0.0
        self._fog_obs1_seen = False
        self._fog_obs2_seen = False
        self._fog_obs2_active = False
        self._fog_obs2_passed = False
        self._fog_obs1_south_lat = 0.069  # conservative default north obs south edge
        self._fog_obs1_age_d = 9.9
        self._fog_obs2_north_lat = -0.069  # conservative default south obs north edge
        self._fog_obs2_age_d = 9.9

        # Post-fog / QR / SW corner state
        self._red_sign_recorded = False
        self._post_fog_entry_dist = 0.0
        self._bottom_entry_dist: float | None = None
        self._qr_stop_dist_bottom = 1.62
        self._qr_cw_latched = False
        self._qr_cw_dist: float | None = None
        self._sw_turn_started = False
        self._sw_turn_start_dist: float | None = None
        self._ne_turn_active = False
        self._se_turn_active = False

        # K-turn state (ENTER_INNER_BRANCH)
        self._kturn_phase = "settle_back"
        self._kturn_start_dist = 0.0

        # Inner loop & side stops
        self._inner_phase = "lower"
        self._inner_entry_dist = 0.0
        self._se_inner_exit_dist: float | None = None
        self._vab_entry_dist = 0.0
        self._vab_pre_steer = False
        self._vab_commit_turn = False
        self._side_stop_target: str | None = None
        self._side_stop_done = False
        self._side_phase = ""
        self._side_start_yaw = 0.0
        self._side_elapsed = 0.0
        self._side_exit_dist = 0.0

        # Corridor & bay recognition / anchoring
        self._corridor_entry_dist = 0.0
        self._corridor_entry_west_m = 0.0
        self._corr_west_m = 0.0
        self._corridor_signs_seen = 0
        self._sign_high = False
        self._v2_target_number: str | None = self.target_bay
        self._v2_turn_dist: float | None = None
        self._v2_last_digit = 0
        self._v2_digit_streak = 0
        self._v2_seen_digits: list[int] = []
        self._v2_target_order: int | None = None
        self._v2_target_peak_w = 0.0
        self._v2_target_peak_west: float | None = None
        self._v2_target_peak_yaw = -270.0
        self._v2_target_sign_anchored = False

        # Bay maneuver state
        self._turn_bay_start_yaw = -270.0
        self._turn_bay_phase = "fwd_pre1"
        self._bay_straight_start_dist = 0.0
        self._bay_blue_trigger_dist: float | None = None
        self._dwell_elapsed_s = 0.0

        # Hint board state
        self.hint_plan: list[dict] | None = None
        self.hint_applied = False
        self._applied_board_sig: tuple | None = None
        self.decoded_boards_log: list[str] = []
        self.park_mode = "forward"
        self._hint_note = ""
        self._qr_wait_done = False
        self._qr_wait_duration = 0.0
        self._qr_wait_elapsed = 0.0
        self._qr_stop_dist = 4.20

    def on_telem(self, telem: TelemMsg) -> None:
        """Integrate IMU gyro and signed wheel encoder on every 50 Hz telemetry packet."""
        if self._last_tick is not None:
            dt = (telem.tick_ms - self._last_tick) / 1000.0
            if 0.001 <= dt <= 0.25:
                self.yaw_deg += math.degrees(telem.yaw_rate_rad_s) * dt
                ds = telem.wheel_v_mps * dt
                self.dist_m += abs(ds)
                if self.state == "FOG_TOF_SLALOM":
                    rel_rad = math.radians(self.yaw_deg - self._fog_yaw_ref)
                    self._fog_lat_m += ds * math.sin(rel_rad)
                    self._fog_obs1_age_d += abs(ds)
                    self._fog_obs2_age_d += abs(ds)
                if self.state == "PARKING_CORRIDOR" or (
                    self.state == "INNER_LOWER_AND_AB"
                    and self._inner_phase == "vertical_ab"
                    and self._vab_commit_turn
                ):
                    # Project onto westbound corridor axis (-270 deg) continuously from NE inner turn start
                    rel_corr = math.radians(self.yaw_deg + 270.0)
                    self._corr_west_m += ds * math.cos(rel_corr)
                self._gyro_lpf = 0.85 * self._gyro_lpf + 0.15 * telem.yaw_rate_rad_s
            elif dt < 0.0:
                self._last_tick = telem.tick_ms
                return
        self._last_tick = telem.tick_ms

    def _near_mid_error(self, perc: PerceptionResult) -> float:
        if perc.near_valid and perc.mid_valid:
            return 0.65 * perc.near_lane_error + 0.35 * perc.mid_lane_error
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
        far_e = abs(perc.far_lane_error) if perc.far_valid else 0.0
        turn_demand = max(
            far_e,
            abs(perc.curvature_preview) * 1.1,
            abs(perc.lane_error),
            abs(gyro) * 0.28,
        )
        t = _clamp((turn_demand - 0.04) / (0.14 - 0.04), 0.0, 1.0)
        return v_straight + (v_corner - v_straight) * t

    def _steer_hp_damped(
        self,
        err: float,
        gyro: float,
        wheel_v: float,
        kp: float = 1.65,
        kd_hp: float = 0.20,
    ) -> float:
        self._filtered_err = 0.55 * self._filtered_err + 0.45 * err
        gyro_hp = gyro - self._gyro_lpf
        gain_scale = (0.24 / max(0.24, abs(wheel_v))) ** 0.40
        steer = kp * gain_scale * self._filtered_err - kd_hp * gyro_hp
        return _clamp(steer, -self.max_steer_rad, self.max_steer_rad)

    def _heading_steer(
        self,
        target_yaw_deg: float,
        gyro: float,
        gain: float = 0.055,
        kd_hp: float = 0.16,
    ) -> float:
        err_deg = target_yaw_deg - self.yaw_deg
        gyro_hp = gyro - self._gyro_lpf
        return _clamp(err_deg * gain - kd_hp * gyro_hp, -self.max_steer_rad, self.max_steer_rad)

    def _heading_steer_damped(
        self,
        target_yaw_deg: float,
        gyro: float,
        gain: float = 0.062,
        kd: float = 0.24,
    ) -> float:
        err_deg = target_yaw_deg - self.yaw_deg
        return _clamp(err_deg * gain - kd * gyro, -self.max_steer_rad, self.max_steer_rad)

    def _heading_steer_reverse(
        self,
        target_yaw_deg: float,
        gyro: float,
        gain: float = 0.058,
        kd: float = 0.22,
    ) -> float:
        """Heading hold while reversing (positive steer decreases yaw_deg)."""
        err_deg = target_yaw_deg - self.yaw_deg
        return _clamp(-err_deg * gain + kd * gyro, -self.max_steer_rad, self.max_steer_rad)

    def _consume_hint_board(self, perc: PerceptionResult) -> None:
        if not perc.hint_decoded:
            return
        sig = (
            perc.hint_board_id,
            perc.hint_park_mode,
            tuple(
                (str(s.get("action", "")), str(s.get("target", "")), float(s.get("duration_s", 0.0)))
                for s in perc.hint_steps
            ),
        )
        if sig == self._applied_board_sig:
            return
        self.hint_plan = list(perc.hint_steps)
        self.park_mode = perc.hint_park_mode
        final_bays = [str(s["target"]) for s in self.hint_plan if s.get("action") == "final_bay"]
        if final_bays:
            self.target_bay = final_bays[-1]
            self._v2_target_number = final_bays[-1]
            self._v2_turn_dist = None
        if not self._side_stop_done:
            side_steps = [str(s.get("target", "B")).upper() for s in self.hint_plan if s.get("action") == "side_stop"]
            self._side_stop_target = side_steps[0] if side_steps else None
        self.hint_applied = True
        self._applied_board_sig = sig
        seq = "→".join(f"{s['action']}{s.get('target', '')}" for s in self.hint_plan)
        note = f" QR#{perc.hint_board_id:02X} {self.park_mode} [{seq}]"
        self._hint_note = note
        self.decoded_boards_log.append(note.strip())
        if len(self.decoded_boards_log) > 12:
            self.decoded_boards_log.pop(0)
        if not self._qr_wait_done:
            wait_steps = [s for s in self.hint_plan if s.get("action") == "wait"]
            if wait_steps:
                self._qr_wait_duration = float(wait_steps[0].get("duration_s", 1.0))
                self._qr_wait_elapsed = 0.0

    def _update_bay_recognition(self, perc: PerceptionResult) -> None:
        if self._v2_target_number is None:
            return
        # Scan East -> West order while turning left into corridor and traversing it
        scanning_order = self.state == "PARKING_CORRIDOR" or (
            self.state == "INNER_LOWER_AND_AB"
            and self._inner_phase == "vertical_ab"
            and self.yaw_deg >= -348.0
        )
        if scanning_order and self._v2_target_order is None:
            digit = perc.bay_digit
            width = perc.bay_sign_width
            score = perc.bay_digit_score
            if digit in (1, 2, 3, 4) and width > 0.04:
                if digit == self._v2_last_digit:
                    self._v2_digit_streak += 1
                else:
                    self._v2_last_digit = digit
                    self._v2_digit_streak = 1
                sharp = score >= 0.88 and width >= 0.12
                if (self._v2_digit_streak >= 2 or sharp) and digit not in self._v2_seen_digits:
                    self._v2_seen_digits.append(digit)
                    if str(digit) == self._v2_target_number:
                        self._v2_target_order = max(0, min(3, len(self._v2_seen_digits) - 1))
            elif digit == 0:
                self._v2_digit_streak = max(0, self._v2_digit_streak - 1)
                if self._v2_digit_streak == 0:
                    self._v2_last_digit = 0

        # Peak-drop pinhole X-anchoring in corridor
        if self.state == "PARKING_CORRIDOR" or (
            self.state == "INNER_LOWER_AND_AB"
            and self._inner_phase == "vertical_ab"
            and self.yaw_deg >= -292.0
        ):
            tgt_int = int(self._v2_target_number)
            if perc.bay_digit == tgt_int and perc.bay_digit_score >= 0.78 and perc.bay_sign_width >= 0.11:
                if perc.bay_sign_width >= self._v2_target_peak_w:
                    self._v2_target_peak_w = perc.bay_sign_width
                    self._v2_target_peak_west = self._corr_west_m
                    self._v2_target_peak_yaw = self.yaw_deg
                elif (
                    not self._v2_target_sign_anchored
                    and self._v2_target_peak_w >= 0.15
                    and perc.bay_sign_width <= self._v2_target_peak_w - 0.008
                ):
                    self._v2_target_sign_anchored = True
            elif (
                not self._v2_target_sign_anchored
                and self._v2_target_peak_w >= 0.15
                and self._v2_target_peak_west is not None
                and (self._corr_west_m - self._v2_target_peak_west) >= 0.018
            ):
                self._v2_target_sign_anchored = True

    def _corridor_target_west(self) -> float | None:
        if self._v2_target_sign_anchored and self._v2_target_peak_west is not None:
            w_pk = max(0.13, self._v2_target_peak_w)
            psi_deg = _clamp(self._v2_target_peak_yaw + 270.0, -30.0, 18.0)
            alpha_rad = math.radians(34.5)
            psi_rad = math.radians(psi_deg)
            ang_rad = alpha_rad - psi_rad
            # Exact 3D projective width-to-distance formula invariant to lateral y_corr and heading psi
            z_est = 0.0728 * math.cos(ang_rad) / w_pk
            est_dx = 0.145 * math.cos(psi_rad) + z_est * math.cos(ang_rad) / math.cos(alpha_rad)
            if self.park_mode == "reverse":
                offset_from_peak = est_dx + 0.454
            else:
                offset_from_peak = est_dx - 0.300
            self._v2_turn_dist = self._v2_target_peak_west + offset_from_peak
            return self._v2_turn_dist
        if self._v2_target_order is not None:
            table = self.CORR_START_REV_BY_ORDER if self.park_mode == "reverse" else self.CORR_START_FWD_BY_ORDER
            return self._corridor_entry_west_m + table[self._v2_target_order]
        return None

    def _update_fog_obstacles(self, telem: TelemMsg) -> tuple[float, float]:
        """Project 15-beam ToF with exact C1 front-nose lever arm (0.2507 m) into fog frame."""
        nearest_north = 9.99
        nearest_south = 9.99
        h = math.radians(self.yaw_deg - self._fog_yaw_ref)
        ch, sh = math.cos(h), math.sin(h)
        nose_dx = self.FRONT_EXTENT_M * ch
        nose_lat = self.FRONT_EXTENT_M * sh

        north_edge_now = 9.99
        south_edge_now = -9.99
        if len(telem.tof_ranges_m) == 15:
            for i, r in enumerate(telem.tof_ranges_m):
                if 0.01 < r < 1.12:
                    bw = h + self.TOF_ANGLES_RAD[i]
                    obs_dx = nose_dx + r * math.cos(bw)
                    obs_lat = self._fog_lat_m + nose_lat + r * math.sin(bw)
                    if obs_dx > 0.02:
                        if obs_lat >= 0.01:
                            nearest_north = min(nearest_north, obs_dx)
                            if obs_dx < 0.85:
                                north_edge_now = min(north_edge_now, obs_lat)
                        elif obs_lat <= -0.01:
                            nearest_south = min(nearest_south, obs_dx)
                            if obs_dx < 0.85:
                                south_edge_now = max(south_edge_now, obs_lat)

        if north_edge_now < 0.25:
            self._fog_obs1_seen = True
            self._fog_obs1_south_lat = 0.55 * self._fog_obs1_south_lat + 0.45 * north_edge_now
            self._fog_obs1_age_d = 0.0
        elif self._fog_obs1_age_d > 0.45:
            self._fog_obs1_south_lat = 0.90 * self._fog_obs1_south_lat + 0.10 * 0.069

        if south_edge_now > -0.25:
            self._fog_obs2_seen = True
            self._fog_obs2_north_lat = 0.55 * self._fog_obs2_north_lat + 0.45 * south_edge_now
            self._fog_obs2_age_d = 0.0
        elif self._fog_obs2_age_d > 0.45:
            self._fog_obs2_north_lat = 0.90 * self._fog_obs2_north_lat + 0.10 * (-0.069)

        return nearest_north, nearest_south

    def _fog_north_barrier_yaw(self, desired_rel_yaw_deg: float) -> float:
        """Clamp positive heading so front-left corner stays inside y <= 2.382 m (arena wall 2.40 m)."""
        # front_left_lat = _fog_lat_m + 0.2507*sin(h) + 0.091*cos(h) <= 0.182
        max_allow = 0.182 - self._fog_lat_m - self.HALF_WIDTH_M
        max_yaw = _clamp(math.degrees(math.asin(_clamp(max_allow / self.FRONT_EXTENT_M, -0.5, 0.5))), -6.0, 15.0)
        return self._fog_yaw_ref + _clamp(desired_rel_yaw_deg, -16.0, max_yaw)

    def compute(
        self,
        perc: PerceptionResult,
        telem: TelemMsg | None,
        dt_s: float = 0.033,
        fps_x10: int = 300,
    ) -> CmdMsg:
        if telem is None:
            return CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=fps_x10)

        if self._last_tick is None or telem.tick_ms != self._last_tick:
            self.on_telem(telem)

        if self._last_compute_tick is not None:
            delta_ms = telem.tick_ms - self._last_compute_tick
            if 1 <= delta_ms <= 250:
                sim_dt = delta_ms / 1000.0
                self._sim_clock_active = True
            elif delta_ms == 0 and self._sim_clock_active:
                sim_dt = 0.0
            else:
                sim_dt = dt_s
        else:
            sim_dt = dt_s
        self._last_compute_tick = telem.tick_ms

        sp = self.SPEED_PROFILE
        gyro = telem.yaw_rate_rad_s
        wheel_v = telem.wheel_v_mps
        v_cmd = 0.0
        steer_cmd = 0.0

        if self.state in ("APPROACH_CROSSWALK", "OUTER_LOOP_PRE_FOG", "OUTER_LOOP_POST_FOG", "INNER_LOWER_AND_AB"):
            self._consume_hint_board(perc)

        self._update_bay_recognition(perc)

        if self.state == "APPROACH_CROSSWALK":
            v_cmd = sp["v_crosswalk"]
            steer_cmd = (
                self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.20)
                if perc.lane_valid
                else self._heading_steer(0.0, gyro)
            )
            if (perc.ped_detected and perc.ped_cx > self.YIELD_TRIGGER_PED_CX) or perc.tof_min_m < 0.46:
                self.state = "YIELD_PEDESTRIAN"
                self._yield_clear_s = 0.0
                v_cmd = 0.0

        elif self.state == "YIELD_PEDESTRIAN":
            v_cmd = 0.0
            steer_cmd = 0.0
            ped_clear = (not perc.ped_detected or perc.ped_cx < self.YIELD_CLEAR_PED_CX) and perc.tof_center_m > 0.55
            if ped_clear:
                self._yield_clear_s += sim_dt
                if self._yield_clear_s >= sp["yield_clear_s"]:
                    self.state = "OUTER_LOOP_PRE_FOG"
            else:
                self._yield_clear_s = 0.0

        elif self.state == "OUTER_LOOP_PRE_FOG":
            v_cmd = self._adaptive_speed(sp["v_pre_fog_straight"], sp["v_pre_fog_corner"], perc, gyro)
            if self.dist_m >= self.CORNER_BRAKE_DIST_M:
                v_cmd = min(v_cmd, sp["v_pre_fog_corner"])
            if self.dist_m < self.CORNER_ENTER_DIST_M:
                if perc.lane_valid:
                    left_err = 0.16 - perc.road_left_edge
                    steer_cmd = self._heading_steer(0.0, gyro, gain=0.045) + _clamp(left_err * 0.45, -0.16, 0.16)
                else:
                    steer_cmd = self._heading_steer(0.0, gyro)
            elif self.yaw_deg > -76.0:
                # Hold crisp R≈0.454 m right turn onto top straight (centerline y=2.20)
                if perc.lane_valid and self.yaw_deg < -68.0:
                    nm = self._near_mid_error(perc)
                    steer_cmd = _clamp(
                        0.55 * (-self.max_steer_rad) + 0.45 * self._steer_hp_damped(nm, gyro, wheel_v, kp=1.80),
                        -self.max_steer_rad,
                        self.max_steer_rad,
                    )
                else:
                    steer_cmd = -self.max_steer_rad
            else:
                steer_cmd = (
                    self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.55)
                    if perc.lane_valid
                    else self._heading_steer_damped(-90.0, gyro)
                )

            if self.yaw_deg <= -82.0 and self._nw_exit_dist is None:
                self._nw_exit_dist = self.dist_m
            if (self.yaw_deg < -78.0 and perc.in_fog) or (self.yaw_deg <= -82.0 and self._nw_exit_dist is not None):
                self.state = "FOG_TOF_SLALOM"
                self._fog_yaw_ref = -90.0
                self._fog_entry_dist = self.dist_m
                self._fog_optical_dist = None
                self._fog_lat_m = 0.0
                self._fog_lat_target_m = 0.0
                self._fog_obs1_seen = False
                self._fog_obs2_seen = False
                self._fog_obs2_active = False
                self._fog_obs2_passed = False
                self._fog_obs1_south_lat = 0.069
                self._fog_obs1_age_d = 9.9
                self._fog_obs2_north_lat = -0.069
                self._fog_obs2_age_d = 9.9

        elif self.state == "FOG_TOF_SLALOM":
            v_cmd = sp["v_fog"]
            fog_d = self.dist_m - self._fog_entry_dist
            nearest_north, nearest_south = self._update_fog_obstacles(telem)

            if perc.in_fog and self._fog_optical_dist is None:
                self._fog_optical_dist = self.dist_m
            opt_d = (self.dist_m - self._fog_optical_dist) if self._fog_optical_dist is not None else None

            # Use live ToF immediately (does not wait for late optical fog_score > 0.42!)
            if self._fog_obs1_seen and not self._fog_obs2_active:
                if (nearest_north > 0.65 and fog_d >= 0.44) or fog_d >= 0.66:
                    self._fog_obs2_active = True
            if self._fog_obs2_active and not self._fog_obs2_passed:
                if (self._fog_obs2_seen and nearest_south > 0.72 and fog_d >= 1.04) or fog_d >= 1.28:
                    self._fog_obs2_passed = True

            if (not self._fog_obs1_seen and nearest_north > 0.80 and fog_d < 0.30) or fog_d < 0.16:
                # Pre-gate visual centering toward y ≈ 2.20 m so car enters fog_gate_0 squarely
                self._fog_lat_target_m = 0.0
                if perc.near_valid and not perc.in_fog:
                    vis_s = self._steer_hp_damped(perc.near_lane_error, gyro, wheel_v, kp=1.75, kd_hp=0.20)
                    hdg_s = self._heading_steer_damped(-90.0, gyro, gain=0.065, kd=0.24)
                    steer_cmd = _clamp(0.75 * vis_s + 0.25 * hdg_s, -self.max_steer_rad, self.max_steer_rad)
                else:
                    steer_cmd = self._heading_steer_damped(-90.0, gyro, gain=0.070, kd=0.24)
                self._fog_lat_m = 0.0
            elif not self._fog_obs2_active:
                # Phase 1: dodge south of live north cylinder (fog_obs_1) while clearing fog_gate_0_l
                self._fog_lat_target_m = _clamp(self._fog_obs1_south_lat - 0.140, -0.095, -0.072)
                lat_err = self._fog_lat_target_m - self._fog_lat_m
                rel_yaw = lat_err * 300.0
                if fog_d < 0.34:
                    rel_yaw = max(rel_yaw, -11.5)
                desired_yaw = self._fog_north_barrier_yaw(rel_yaw)
                steer_cmd = self._heading_steer_damped(desired_yaw, gyro, gain=0.075, kd=0.24)
            elif not self._fog_obs2_passed:
                # Phase 2: weave north of live south cylinder (fog_obs_2) within fog_gate_1_r bound
                self._fog_lat_target_m = _clamp(self._fog_obs2_north_lat + 0.145, 0.055, 0.080)
                lat_err = self._fog_lat_target_m - self._fog_lat_m
                rel_yaw = _clamp(lat_err * 340.0, -14.0, 15.0)
                # Tighten north heading as we approach fog_gate_1_r (x=2.15, y_bot=2.335)
                if fog_d >= 1.04:
                    max_allow = 0.125 - self._fog_lat_m - self.HALF_WIDTH_M
                    cap = _clamp(math.degrees(math.asin(_clamp(max_allow / self.FRONT_EXTENT_M, -0.5, 0.5))), -10.0, 10.0)
                    rel_yaw = min(rel_yaw, cap)
                desired_yaw = self._fog_north_barrier_yaw(rel_yaw)
                steer_cmd = self._heading_steer_damped(desired_yaw, gyro, gain=0.075, kd=0.24)
            else:
                # Phase 3: return glide to road center through fog_gate_1 (x = 2.15)
                self._fog_lat_target_m = 0.0
                lat_err = self._fog_lat_target_m - self._fog_lat_m
                desired_yaw = self._fog_north_barrier_yaw(lat_err * 280.0)
                steer_cmd = self._heading_steer_damped(desired_yaw, gyro, gain=0.072, kd=0.24)

            if not perc.in_fog and fog_d > 1.55:
                self.state = "OUTER_LOOP_POST_FOG"
                self._post_fog_entry_dist = self.dist_m
                self._filtered_err = 0.0
                self._sw_turn_started = False
                self._sw_turn_start_dist = None
                self._ne_turn_active = False
                self._se_turn_active = False

        elif self.state == "QR_WAIT":
            if self._bottom_entry_dist is not None:
                rem = self._qr_stop_dist_bottom - (self.dist_m - self._bottom_entry_dist)
            else:
                rem = self._qr_stop_dist - (self.dist_m - self._post_fog_entry_dist)
            if rem > 0.0:
                v_cmd = 0.16
                steer_cmd = self._heading_steer_damped(-270.0, gyro, gain=0.055, kd=0.22)
            else:
                v_cmd = 0.0
                steer_cmd = 0.0
                if abs(wheel_v) < 0.05:
                    self._qr_wait_elapsed += sim_dt
                dwell_target = self._qr_wait_duration + 0.16
                if self._qr_wait_elapsed >= dwell_target:
                    self._qr_wait_done = True
                    self.state = "OUTER_LOOP_POST_FOG"

        elif self.state == "OUTER_LOOP_POST_FOG":
            if perc.red_sign_seen and -295.0 <= self.yaw_deg <= -230.0:
                self._red_sign_recorded = True
            if self.yaw_deg <= -264.0 and self._bottom_entry_dist is None:
                self._bottom_entry_dist = self.dist_m

            if (
                self._bottom_entry_dist is not None
                and not self._qr_cw_latched
                and perc.crosswalk_detected
            ):
                d_b = self.dist_m - self._bottom_entry_dist
                if 0.35 <= d_b <= 1.80:
                    self._qr_cw_latched = True
                    self._qr_cw_dist = self.dist_m
                    self._qr_stop_dist_bottom = _clamp(d_b + 0.71, 1.05, 1.85)

            v_cmd = self._adaptive_speed(sp["v_outer_straight"], sp["v_outer_corner"], perc, gyro)

            near_stop_box = False
            if self.hint_applied and not self._qr_wait_done and self._qr_wait_duration > 0.0:
                if self._bottom_entry_dist is not None:
                    near_stop_box = (self.dist_m - self._bottom_entry_dist) >= (self._qr_stop_dist_bottom - 0.14)
                else:
                    near_stop_box = self.yaw_deg <= -264.0 and (self.dist_m - self._post_fog_entry_dist) >= (self._qr_stop_dist - 0.14)

            # Check SW corner entry (after QR wait or past crosswalk on bottom straight)
            if self.yaw_deg <= -264.0 and not self._sw_turn_started:
                can_turn_sw = self._qr_wait_done or (not self._qr_wait_duration > 0.0 and self._qr_cw_latched)
                if can_turn_sw:
                    if self._qr_cw_dist is not None:
                        if (self.dist_m - self._qr_cw_dist) >= 0.85:
                            self._sw_turn_started = True
                    elif self._bottom_entry_dist is not None and (self.dist_m - self._bottom_entry_dist) >= 1.45:
                        self._sw_turn_started = True
                elif (self.dist_m - self._post_fog_entry_dist) >= 5.20:
                    self._sw_turn_started = True

            if near_stop_box:
                self.state = "QR_WAIT"
                self._qr_wait_elapsed = 0.0
                v_cmd = 0.16
                steer_cmd = self._heading_steer_damped(-270.0, gyro, gain=0.055, kd=0.22)
            elif self._sw_turn_started:
                v_cmd = sp["v_outer_corner"]
                steer_cmd = -self.max_steer_rad
                if self.yaw_deg <= -357.5:
                    self.state = "ENTER_INNER_BRANCH"
                    self._kturn_phase = "settle_back"
                    self._kturn_start_dist = self.dist_m
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0
            elif perc.lane_valid:
                nm_err = self._near_mid_error(perc)
                if self.yaw_deg <= -264.0:
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.20 - nl
                    blend_err = 0.45 * left_err + 0.55 * nm_err
                    steer_cmd = self._steer_hp_damped(blend_err, gyro, wheel_v, kp=1.55, kd_hp=0.20)
                else:
                    pf_d = self.dist_m - self._post_fog_entry_dist
                    if (
                        not self._ne_turn_active
                        and pf_d >= 0.30
                        and -168.0 < self.yaw_deg <= -75.0
                        and perc.near_valid
                        and perc.near_right_edge >= 0.98
                        and perc.lane_error <= -0.14
                    ):
                        self._ne_turn_active = True
                    if (
                        not self._se_turn_active
                        and -258.0 < self.yaw_deg <= -168.0
                        and perc.near_valid
                        and perc.near_right_edge >= 0.98
                        and perc.lane_error <= -0.14
                    ):
                        self._se_turn_active = True

                    if self._ne_turn_active:
                        v_cmd = sp["v_outer_corner"]
                        steer_cmd = -self.max_steer_rad
                        if self.yaw_deg <= -172.0:
                            self._ne_turn_active = False
                    elif self._se_turn_active:
                        v_cmd = sp["v_outer_corner"]
                        steer_cmd = -self.max_steer_rad
                        if self.yaw_deg <= -262.0:
                            self._se_turn_active = False
                    elif pf_d < 0.30:
                        steer_cmd = self._steer_hp_damped(nm_err, gyro, wheel_v, kp=1.65, kd_hp=0.20)
                    else:
                        far_e = perc.far_lane_error if perc.far_valid else 0.0
                        in_turn_preview = far_e < -0.10 or perc.curvature_preview < -0.10
                        if in_turn_preview:
                            v_cmd = min(v_cmd, sp["v_outer_corner"])
                        # Bias slightly outward (left) on east straight, blend smoothly around NE/SE
                        nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                        if -185.0 <= self.yaw_deg <= -175.0 and not in_turn_preview:
                            left_err = 0.14 - nl
                            blend_err = 0.35 * left_err + 0.65 * nm_err
                        else:
                            blend_err = 0.72 * nm_err + 0.28 * (far_e if in_turn_preview else nm_err)
                        steer_cmd = self._steer_hp_damped(blend_err, gyro, wheel_v, kp=1.80, kd_hp=0.18)
            else:
                steer_cmd = -self.max_steer_rad

        elif self.state == "ENTER_INNER_BRANCH":
            # 3-point K-turn onto inner_loop_u (y = 0.65, heading East = -450 deg)
            if self._kturn_phase == "settle_back":
                v_cmd = 0.0
                steer_cmd = 0.0
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and abs(telem.steer_rad) < 0.06) or self._phase_timer_s >= 0.50:
                    self._kturn_phase = "rev_south"
                    self._kturn_start_dist = self.dist_m
                    self._phase_timer_s = 0.0
            elif self._kturn_phase == "rev_south":
                v_cmd = -sp["v_kturn_rev"]
                steer_cmd = self._heading_steer_reverse(-360.0, gyro, gain=0.058, kd=0.22)
                if (self.dist_m - self._kturn_start_dist) >= 0.27:
                    self._kturn_phase = "pre_fwd_arc"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = -self.max_steer_rad
            elif self._kturn_phase == "pre_fwd_arc":
                v_cmd = 0.0
                steer_cmd = -self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad <= -0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.50:
                    self._kturn_phase = "fwd_arc"
                    self._phase_timer_s = 0.0
            elif self._kturn_phase == "fwd_arc":
                v_cmd = sp["v_kturn_fwd"]
                steer_cmd = -self.max_steer_rad
                if self.yaw_deg <= -414.0:
                    self._kturn_phase = "pre_rev_arc"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = self.max_steer_rad
            elif self._kturn_phase == "pre_rev_arc":
                v_cmd = 0.0
                steer_cmd = self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad >= 0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.50:
                    self._kturn_phase = "rev_arc"
                    self._phase_timer_s = 0.0
            elif self._kturn_phase == "rev_arc":
                v_cmd = -sp["v_kturn_rev"]
                steer_cmd = self.max_steer_rad
                if self.yaw_deg <= -448.5:
                    self._kturn_phase = "pre_exit"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0
            else:
                v_cmd = 0.0
                steer_cmd = 0.0
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and abs(telem.steer_rad) < 0.06) or self._phase_timer_s >= 0.50:
                    self.state = "INNER_LOWER_AND_AB"
                    self._inner_phase = "lower"
                    self._inner_entry_dist = self.dist_m
                    self._se_inner_exit_dist = None
                    self._vab_pre_steer = False
                    self._vab_commit_turn = False
                    self._filtered_err = 0.0

        elif self.state == "SIDE_STOP":
            if self._side_phase == "pre_enter":
                v_cmd = 0.0
                steer_cmd = -self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad <= -0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.50:
                    self._side_phase = "enter"
                    self._side_start_yaw = self.yaw_deg
                    self._phase_timer_s = 0.0
            elif self._side_phase == "enter":
                v_cmd = 0.16
                steer_cmd = -self.max_steer_rad
                arc_target = 40.0 if self._side_stop_target == "A" else 48.0
                if self.yaw_deg <= self._side_start_yaw - arc_target:
                    self._side_phase = "dwell"
                    self._side_elapsed = 0.0
                    v_cmd = 0.0
                    steer_cmd = -self.max_steer_rad
            elif self._side_phase == "dwell":
                v_cmd = 0.0
                steer_cmd = -self.max_steer_rad
                if abs(wheel_v) < 0.05:
                    self._side_elapsed += sim_dt
                if self._side_elapsed >= 1.00:
                    self._side_phase = "exit"
            elif self._side_phase == "exit":
                v_cmd = -0.15
                steer_cmd = -self.max_steer_rad
                if self.yaw_deg >= self._side_start_yaw - 1.5:
                    self._side_phase = "pre_resume"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = self.max_steer_rad if self._side_stop_target == "A" else 0.0
            else:
                v_cmd = 0.0
                steer_cmd = self.max_steer_rad if self._side_stop_target == "A" else 0.0
                self._phase_timer_s += sim_dt
                if abs(wheel_v) < 0.025 and self._phase_timer_s >= 0.25:
                    self._side_stop_done = True
                    self.state = "INNER_LOWER_AND_AB"
                    self._inner_phase = "vertical_ab"
                    self._se_inner_exit_dist = None
                    self._vab_entry_dist = self.dist_m
                    self._vab_pre_steer = False
                    self._vab_commit_turn = False
                    self._filtered_err = 0.0

        elif self.state == "INNER_LOWER_AND_AB":
            if self._inner_phase == "lower":
                v_cmd = self._adaptive_speed(sp["v_inner_lower_straight"], sp["v_inner_corner"], perc, gyro)
                in_d = self.dist_m - self._inner_entry_dist
                if perc.lane_valid:
                    steer_cmd = self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.60, kd_hp=0.20)
                else:
                    steer_cmd = self._heading_steer_damped(-450.0, gyro)
                curve_ahead = (
                    (perc.far_valid and perc.far_lane_error > 0.07)
                    or perc.curvature_preview > 0.07
                    or (perc.near_valid and perc.near_left_edge <= 0.03 and perc.lane_error >= 0.14)
                )
                if (in_d >= 1.58 and curve_ahead) or in_d >= 1.76:
                    self._inner_phase = "vertical_ab"
                    self._vab_entry_dist = self.dist_m
                    self._vab_pre_steer = False
                    self._vab_commit_turn = False
            elif self._inner_phase == "vertical_ab":
                if not self._vab_commit_turn and not self._vab_pre_steer:
                    if self._side_stop_target and not self._side_stop_done:
                        trigger_yaw = -390.0 if self._side_stop_target == "A" else -370.0
                        if self.yaw_deg >= trigger_yaw and self.yaw_deg > -445.0:
                            self.state = "SIDE_STOP"
                            self._side_phase = "pre_enter"
                            self._side_start_yaw = self.yaw_deg
                            self._side_elapsed = 0.0
                            self._phase_timer_s = 0.0
                            return CmdMsg(target_v_mps=0.0, target_steer_rad=-self.max_steer_rad, algo_fps_x10=fps_x10)
                    if self.yaw_deg >= -372.0:
                        if self._se_inner_exit_dist is None:
                            self._se_inner_exit_dist = self.dist_m
                        v_cmd = sp["v_vertical_ab"]
                        if perc.near_valid and perc.near_right_edge < 0.90:
                            target_yaw = -360.0 + _clamp(perc.near_lane_error * 18.0, -5.0, 5.0)
                        else:
                            target_yaw = -360.0
                        steer_cmd = self._heading_steer_damped(target_yaw, gyro, gain=0.058, kd=0.22)
                        se_d = self.dist_m - self._se_inner_exit_dist
                        optical_ne = (
                            self.yaw_deg >= -368.0
                            and perc.center_blue_row >= 0.720
                            and se_d >= 0.10
                        )
                        if optical_ne or se_d >= 0.50:
                            self._vab_pre_steer = True
                            self._phase_timer_s = 0.0
                            v_cmd = 0.0
                            steer_cmd = self.max_steer_rad
                    else:
                        v_cmd = sp["v_inner_corner"]
                        steer_cmd = self.max_steer_rad
                elif self._vab_pre_steer and not self._vab_commit_turn:
                    v_cmd = 0.0
                    steer_cmd = self.max_steer_rad
                    self._phase_timer_s += sim_dt
                    if (abs(wheel_v) < 0.025 and telem.steer_rad >= 0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.50:
                        self._vab_commit_turn = True
                        self._corr_west_m = 0.0
                        self._phase_timer_s = 0.0
                else:
                    v_cmd = 0.22
                    steer_cmd = self.max_steer_rad
                    if self.yaw_deg >= -271.5:
                        self.state = "PARKING_CORRIDOR"
                        self._vab_pre_steer = False
                        self._vab_commit_turn = False
                        self._corridor_entry_dist = self.dist_m
                        self._corridor_entry_west_m = self._corr_west_m
                        self._corridor_signs_seen = 0
                        self._sign_high = False
                        self._filtered_err = 0.0

        elif self.state == "PARKING_CORRIDOR":
            target_west = self._corridor_target_west()
            rev_needed = target_west is not None and (target_west < self._corr_west_m - 0.012)

            if rev_needed:
                v_cmd = 0.0 if wheel_v > 0.03 else -sp["v_corridor_crawl"]
                steer_cmd = self._heading_steer_reverse(-270.0, gyro, gain=0.055, kd=0.22)
            else:
                if perc.lane_valid:
                    nr = perc.near_right_edge if perc.near_valid else perc.road_right_edge
                    if nr >= 0.96:
                        steer_cmd = self._heading_steer_damped(-270.0, gyro, gain=0.055, kd=0.22)
                    else:
                        nr_target = 0.72 if self.park_mode == "reverse" else 0.58
                        lat_yaw_offset = _clamp((nr_target - nr) * 75.0, -7.0, 7.0)
                        steer_cmd = self._heading_steer_damped(-270.0 + lat_yaw_offset, gyro, gain=0.055, kd=0.22)
                else:
                    steer_cmd = self._heading_steer_damped(-270.0, gyro, gain=0.050, kd=0.22)

                crawling = (
                    (self._v2_target_peak_w >= 0.13 and not self._v2_target_sign_anchored)
                    or (target_west is not None and abs(target_west - self._corr_west_m) < 0.14)
                )
                v_cmd = sp["v_corridor_crawl"] if crawling else sp["v_corridor"]

            if perc.bay_sign_right and not self._sign_high:
                self._sign_high = True
            elif not perc.bay_sign_right and self._sign_high:
                self._sign_high = False
                self._corridor_signs_seen += 1

            # Wait until target sign is anchored (or fallback order distance reached) before entering bay
            ready = False
            if target_west is not None:
                if self._v2_target_sign_anchored:
                    if rev_needed:
                        ready = self._corr_west_m <= target_west + 0.008
                    else:
                        ready = self._corr_west_m >= target_west - 0.008
                elif self._v2_target_order is not None:
                    # Wait for anchoring when moving forward if we might still see the sign
                    if rev_needed:
                        ready = self._corr_west_m <= target_west + 0.008
                    else:
                        ready = self._corr_west_m >= target_west - 0.008
            if ready:
                self.state = "TURN_INTO_BAY"
                self._turn_bay_start_yaw = self.yaw_deg
                self._turn_bay_phase = "rev_pre1" if self.park_mode == "reverse" else "fwd_pre1"
                self._phase_timer_s = 0.0
                self._bay_blue_trigger_dist = None
                v_cmd = 0.0
                steer_cmd = self.max_steer_rad

        elif self.state == "TURN_INTO_BAY":
            if self._turn_bay_phase == "fwd_pre1":
                v_cmd = 0.0
                steer_cmd = self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad >= 0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.55:
                    self._turn_bay_phase = "fwd_arc1"
                    self._phase_timer_s = 0.0
            elif self._turn_bay_phase == "fwd_arc1":
                v_cmd = sp["v_bay_arc_fwd"]
                steer_cmd = self.max_steer_rad
                if self.yaw_deg >= -214.0:
                    self._turn_bay_phase = "fwd_pre2"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = -self.max_steer_rad
            elif self._turn_bay_phase == "fwd_pre2":
                v_cmd = 0.0
                steer_cmd = -self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad <= -0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.55:
                    self._turn_bay_phase = "fwd_arc2"
                    self._phase_timer_s = 0.0
            elif self._turn_bay_phase == "fwd_arc2":
                v_cmd = -sp["v_bay_arc_rev"]
                steer_cmd = -self.max_steer_rad
                if self.yaw_deg >= -181.5:
                    self._turn_bay_phase = "fwd_pre3"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0
            elif self._turn_bay_phase == "fwd_pre3":
                v_cmd = 0.0
                steer_cmd = 0.0
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and abs(telem.steer_rad) < 0.06) or self._phase_timer_s >= 0.55:
                    self._turn_bay_phase = "fwd_straight"
                    self._bay_straight_start_dist = self.dist_m
                    self._bay_blue_trigger_dist = None
                    self._phase_timer_s = 0.0
            elif self._turn_bay_phase == "fwd_straight":
                v_cmd = 0.12
                steer_cmd = self._heading_steer_damped(-180.0, gyro, gain=0.055, kd=0.22)
                sd = self.dist_m - self._bay_straight_start_dist
                if self._bay_blue_trigger_dist is None and perc.center_blue_row >= 0.86 and sd >= 0.08:
                    self._bay_blue_trigger_dist = self.dist_m
                opt_done = self._bay_blue_trigger_dist is not None and (self.dist_m - self._bay_blue_trigger_dist) >= 0.058
                if (opt_done and sd >= 0.14) or sd >= 0.34:
                    self.state = "PARKED_DWELL"
                    self._dwell_elapsed_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0
            elif self._turn_bay_phase == "rev_pre1":
                v_cmd = 0.0
                steer_cmd = self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad >= 0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.55:
                    self._turn_bay_phase = "rev_arc"
                    self._phase_timer_s = 0.0
            elif self._turn_bay_phase == "rev_arc":
                v_cmd = -sp["v_bay_arc_rev"]
                steer_cmd = self.max_steer_rad
                if self.yaw_deg <= -358.5:
                    self._turn_bay_phase = "rev_pre2"
                    self._phase_timer_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0
            elif self._turn_bay_phase == "rev_pre2":
                v_cmd = 0.0
                steer_cmd = 0.0
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and abs(telem.steer_rad) < 0.06) or self._phase_timer_s >= 0.55:
                    self._turn_bay_phase = "rev_straight"
                    self._bay_straight_start_dist = self.dist_m
                    self._phase_timer_s = 0.0
            else:  # rev_straight
                v_cmd = -0.10
                steer_cmd = self._heading_steer_reverse(-360.0, gyro, gain=0.055, kd=0.22)
                sd = self.dist_m - self._bay_straight_start_dist
                opt_done = 0.0 < perc.center_blue_row <= 0.672
                if opt_done or sd >= 0.09:
                    self.state = "PARKED_DWELL"
                    self._dwell_elapsed_s = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0

        elif self.state == "PARKED_DWELL":
            v_cmd = 0.0
            steer_cmd = 0.0
            self._dwell_elapsed_s += sim_dt

        return CmdMsg(target_v_mps=v_cmd, target_steer_rad=steer_cmd, algo_fps_x10=fps_x10)
