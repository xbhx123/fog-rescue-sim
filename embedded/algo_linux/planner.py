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
    YIELD_TRIGGER_PED_CX = 0.25
    YIELD_CLEAR_PED_CX = 0.21
    # The FPV camera sits 0.145 m ahead of the rear-axle state point, so the NW corner is
    # already in view before dist_m reaches the old 1.02 m switch. Brake earlier and start
    # tracking the outer-left edge earlier so the R=0.30 m arc is completed before lane loss.
    CORNER_BRAKE_DIST_M = 0.78
    CORNER_ENTER_DIST_M = 0.86

    BAY_TURN_DIST_M = {
        "3": 0.055,
        "2": 0.290,
        "4": 0.555,
        "1": 0.805,
    }

    # Exact 15-beam ToF angles in radians: index 0 = -28 deg (right/south), index 14 = +28 deg (left/north)
    TOF_ANGLES_RAD = [math.radians(-28.0 + 4.0 * i) for i in range(15)]

    def __init__(self, target_bay: str = "4", max_steer_deg: float = 34.0, vision_v2: bool = False) -> None:
        self.target_bay = str(target_bay)
        self.vision_v2 = bool(vision_v2)
        self.max_steer_rad = math.radians(max_steer_deg)
        self.reset()

    def reset(self) -> None:
        self.state = "APPROACH_CROSSWALK"
        self.yaw_deg = 0.0
        self.dist_m = 0.0
        self._last_tick: int | None = None
        self._last_compute_tick: int | None = None
        self._sim_clock_active: bool = False
        self._gyro_lpf = 0.0
        self._prev_err = 0.0

        self._yield_clear_s = 0.0
        self._nw_exit_dist: float | None = None
        self._fog_yaw_ref = -90.0
        self._fog_entry_dist = 0.0
        self._fog_optical_dist: float | None = None
        self._fog_lat_m = 0.0
        self._fog_lat_target_m = 0.0
        self._fog_obs1_seen = False
        self._fog_obs2_seen = False
        self._red_sign_recorded = False
        self._post_fog_entry_dist = 0.0
        self._bottom_entry_dist: float | None = None
        self._qr_stop_dist_bottom = 1.88
        self._qr_cw_latched = False

        self._inner_phase = "lower"
        self._vab_pre_steer = False
        self._vab_commit_turn = False
        self._corridor_entry_dist = 0.0
        self._corridor_signs_seen = 0
        self._sign_high = False
        self._turn_bay_start_yaw = -270.0
        self._turn_bay_phase = "arc"
        self._bay_straight_start_dist = 0.0
        self._dwell_elapsed_s = 0.0
        self._phase_timer_s = 0.0
        self._filtered_err = 0.0

        self.hint_plan: list[dict] | None = None
        self.hint_applied = False
        self._applied_board_sig: tuple | None = None
        self.decoded_boards_log: list[str] = []
        self.park_mode = "forward"
        self._hint_note = ""
        self._qr_wait_done = False
        self._qr_wait_duration = 0.0
        self._qr_wait_elapsed = 0.0
        self._qr_stop_dist = 4.77
        self._v2_target_number: str | None = None
        self._v2_turn_dist: float | None = None
        self._v2_turn_done = False
        self._v2_last_digit = 0
        self._v2_digit_streak = 0
        self._v2_seen_digits: list[int] = []
        self._v2_target_order: int | None = None
        self._v2_target_peak_w: float = 0.0
        self._v2_target_peak_dist: float | None = None
        self._v2_target_peak_yaw: float = -270.0
        self._v2_target_sign_anchored: bool = False
        self._side_stop_target: str | None = None
        self._side_stop_done = False
        self._side_phase = ""
        self._side_start_yaw = 0.0
        self._side_elapsed = 0.0
        self._side_exit_dist = 0.0
        self._vab_entry_dist = 0.0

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

    def _heading_steer_damped(
        self,
        target_yaw_deg: float,
        gyro: float,
        gain: float = 0.055,
        kd: float = 0.24,
    ) -> float:
        err_deg = target_yaw_deg - self.yaw_deg
        return _clamp(err_deg * gain - kd * gyro, -self.max_steer_rad, self.max_steer_rad)

    def _consume_hint_board(self, perc: PerceptionResult) -> None:
        """Apply a decoded FRS-1 QR hint board if its signature differs from the active plan."""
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
            if self.vision_v2:
                self._v2_target_number = final_bays[-1]
                self._v2_turn_dist = None
        if self.vision_v2 and not self._side_stop_done:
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

    def _fog_barrier_desired_yaw(self) -> float:
        """Compute fog slalom heading bounded smoothly so front bumper stays inside y <= 2.40 m."""
        lat_err = self._fog_lat_target_m - self._fog_lat_m
        max_north_yaw = _clamp((0.068 - self._fog_lat_m) * 260.0, 1.5, 16.0)
        min_south_yaw = _clamp((-0.068 - self._fog_lat_m) * 260.0, -16.0, -1.5)
        return self._fog_yaw_ref + _clamp(lat_err * 320.0, min_south_yaw, max_north_yaw)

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

        # Vision v2 bay-sign recognition starts while finishing the left turn onto the
        # parking corridor (camera already faces the sign row) so the first/easternmost
        # sign is seen before it clips the right image edge.  First-time confirmations
        # then arrive in physical encounter order east -> west (slots 3,2,1,0).
        if self.vision_v2 and self._v2_target_number is not None and self._v2_target_order is None:
            scanning = self.state == "PARKING_CORRIDOR" or (
                self.state == "INNER_LOWER_AND_AB"
                and self._inner_phase == "vertical_ab"
                and self.yaw_deg >= -340.0
            )
            if scanning:
                digit = perc.bay_digit
                width = perc.bay_sign_width
                score = perc.bay_digit_score
                if digit in (1, 2, 3, 4) and width > 0.04:
                    if digit == self._v2_last_digit:
                        self._v2_digit_streak += 1
                    else:
                        self._v2_last_digit = digit
                        self._v2_digit_streak = 1
                    sharp = score >= 0.90 and width >= 0.13
                    if (self._v2_digit_streak >= 2 or sharp) and digit not in self._v2_seen_digits:
                        self._v2_seen_digits.append(digit)
                        if str(digit) == self._v2_target_number:
                            self._v2_target_order = max(0, min(3, len(self._v2_seen_digits) - 1))
                elif digit == 0:
                    self._v2_digit_streak = max(0, self._v2_digit_streak - 1)
                    if self._v2_digit_streak == 0:
                        self._v2_last_digit = 0

        # Visual peak-drop X-anchoring for the target bay sign in the parking corridor
        if self.vision_v2 and self._v2_target_number is not None and (
            self.state == "PARKING_CORRIDOR"
            or (
                self.state == "INNER_LOWER_AND_AB"
                and self._inner_phase == "vertical_ab"
                and self.yaw_deg >= -290.0
            )
        ):
            tgt_int = int(self._v2_target_number)
            if perc.bay_digit == tgt_int and perc.bay_digit_score >= 0.80 and perc.bay_sign_width >= 0.12:
                if perc.bay_sign_width >= self._v2_target_peak_w:
                    self._v2_target_peak_w = perc.bay_sign_width
                    self._v2_target_peak_dist = self.dist_m
                    self._v2_target_peak_yaw = self.yaw_deg
                elif (
                    not self._v2_target_sign_anchored
                    and self._v2_target_peak_w >= 0.16
                    and perc.bay_sign_width <= self._v2_target_peak_w - 0.008
                ):
                    self._v2_target_sign_anchored = True
            elif (
                not self._v2_target_sign_anchored
                and self._v2_target_peak_w >= 0.16
                and self._v2_target_peak_dist is not None
                and (self.dist_m - self._v2_target_peak_dist) >= 0.016
            ):
                self._v2_target_sign_anchored = True

        if self.state == "APPROACH_CROSSWALK":
            v_cmd = sp["v_crosswalk"]
            steer_cmd = (
                self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.10)
                if perc.lane_valid
                else self._heading_steer(0.0, gyro)
            )
            # Hysteresis: only yield for a pedestrian still right of the left-quarter of the
            # image. A pedestrian that has finished crossing at x=0.035 m projects to cx~0.19
            # from the start pose, so the old clear threshold (0.14) was unreachable and the
            # vehicle stayed in YIELD_PEDESTRIAN forever.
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
            if perc.lane_valid:
                if self.dist_m < self.CORNER_ENTER_DIST_M:
                    # Stay firmly on west outer straight past the y=1.72 T-junction mouth
                    left_err = 0.16 - perc.road_left_edge
                    steer_cmd = self._heading_steer(0.0, gyro, gain=0.04) + _clamp(left_err * 0.45, -0.18, 0.18)
                elif self.yaw_deg > -78.0:
                    # Track outer LEFT edge around NW corner using near+mid only
                    nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                    left_err = 0.15 - nl
                    steer_cmd = self._steer_hp_damped(left_err, gyro, wheel_v, kp=2.20, kd_hp=0.15)
                else:
                    steer_cmd = self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.35)
            else:
                # Blind recovery while already at the corner: commit to the right turn instead
                # of the old 0.045 gain which only produced ~4 deg of steering at 0.6 m/s.
                if self.dist_m >= self.CORNER_ENTER_DIST_M:
                    steer_cmd = self._heading_steer(-90.0, gyro, gain=0.42, kd_hp=0.20)
                else:
                    steer_cmd = self._heading_steer(-90.0, gyro)

            if self.yaw_deg <= -80.0 and self._nw_exit_dist is None:
                self._nw_exit_dist = self.dist_m

            if (self.yaw_deg < -76.0 and perc.in_fog) or (
                self.vision_v2
                and self.yaw_deg <= -80.0
                and self._nw_exit_dist is not None
                and (self.dist_m - self._nw_exit_dist) >= 0.04
            ):
                self.state = "FOG_TOF_SLALOM"
                self._fog_yaw_ref = -90.0
                self._fog_entry_dist = self.dist_m
                self._fog_optical_dist = None
                self._fog_lat_m = 0.0
                self._fog_lat_target_m = 0.0 if self.vision_v2 else -0.100
                self._fog_obs1_seen = False
                self._fog_obs2_seen = False

        elif self.state == "FOG_TOF_SLALOM":
            v_cmd = 0.28 if self.vision_v2 else sp["v_fog"]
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

            if self.vision_v2:
                if perc.in_fog and self._fog_optical_dist is None:
                    self._fog_optical_dist = self.dist_m
                opt_d = (self.dist_m - self._fog_optical_dist) if self._fog_optical_dist is not None else None

                # Pre-gate centering on near scanline only, targeting y0 ≈ 2.196 ± 0.004 m
                if fog_d < 0.24 and self._fog_optical_dist is None:
                    self._fog_lat_target_m = 0.000
                    if perc.near_valid and not perc.in_fog:
                        vis_s = self._steer_hp_damped(perc.near_lane_error + 0.055, gyro, wheel_v, kp=1.65, kd_hp=0.18)
                        hdg_s = self._heading_steer_damped(-90.0, gyro, gain=0.055, kd=0.22)
                        steer_cmd = _clamp(0.80 * vis_s + 0.20 * hdg_s, -self.max_steer_rad, self.max_steer_rad)
                    else:
                        steer_cmd = self._heading_steer_damped(-90.0, gyro, gain=0.065, kd=0.22)
                    self._fog_lat_m = 0.0
                else:
                    phase1_active = (opt_d < 0.11) if opt_d is not None else (fog_d < 0.64)
                    phase2_active = (opt_d < 0.70) if opt_d is not None else (fog_d < 1.23)
                    if phase1_active:
                        if nearest_north < 0.95:
                            self._fog_obs1_seen = True
                        self._fog_lat_target_m = -0.054
                        lat_err = self._fog_lat_target_m - self._fog_lat_m
                        desired_yaw = self._fog_yaw_ref + _clamp(lat_err * 300.0, -14.0, 14.0)
                        steer_cmd = self._heading_steer_damped(desired_yaw, gyro, gain=0.068, kd=0.22)
                    elif phase2_active:
                        if nearest_south < 0.95:
                            self._fog_obs2_seen = True
                        self._fog_lat_target_m = 0.062
                        lat_err = self._fog_lat_target_m - self._fog_lat_m
                        max_north_yaw = _clamp((0.070 - self._fog_lat_m) * 280.0, 1.5, 17.0)
                        desired_yaw = self._fog_yaw_ref + _clamp(lat_err * 340.0, -14.0, max_north_yaw)
                        steer_cmd = self._heading_steer_damped(desired_yaw, gyro, gain=0.072, kd=0.22)
                    else:
                        # Return glide to road center through fog_gate_1
                        self._fog_lat_target_m = 0.000
                        lat_err = self._fog_lat_target_m - self._fog_lat_m
                        desired_yaw = self._fog_yaw_ref + _clamp(lat_err * 260.0, -13.0, 13.0)
                        steer_cmd = self._heading_steer_damped(desired_yaw, gyro, gain=0.068, kd=0.22)
            else:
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

        elif self.state == "QR_WAIT":
            # Stop inside the hint-board stop box using bottom-straight anchored odometry, dwell, then resume.
            if self.vision_v2 and self._bottom_entry_dist is not None:
                rem = self._qr_stop_dist_bottom - (self.dist_m - self._bottom_entry_dist)
            else:
                rem = self._qr_stop_dist - (self.dist_m - self._post_fog_entry_dist)
            if rem > 0.0:
                v_cmd = 0.16
                steer_cmd = self._heading_steer(-270.0, gyro, gain=0.05, kd_hp=0.12)
            else:
                v_cmd = 0.0
                steer_cmd = 0.0
                if abs(wheel_v) < 0.05:
                    self._qr_wait_elapsed += sim_dt
                dwell_target = self._qr_wait_duration + (0.18 if self.vision_v2 else 0.0)
                if self._qr_wait_elapsed >= dwell_target:
                    self._qr_wait_done = True
                    self.state = "OUTER_LOOP_POST_FOG"

        elif self.state == "OUTER_LOOP_POST_FOG":
            if perc.red_sign_seen and -295.0 <= self.yaw_deg <= -230.0:
                self._red_sign_recorded = True
            if self.yaw_deg <= -264.0 and self._bottom_entry_dist is None:
                self._bottom_entry_dist = self.dist_m

            if (
                self.vision_v2
                and self._bottom_entry_dist is not None
                and not self._qr_cw_latched
                and perc.crosswalk_detected
            ):
                d_b = self.dist_m - self._bottom_entry_dist
                if 1.15 <= d_b <= 1.75:
                    self._qr_cw_latched = True
                    self._qr_stop_dist_bottom = _clamp(d_b + 0.54, 1.76, 1.98)

            v_cmd = self._adaptive_speed(sp["v_outer_straight"], sp["v_outer_corner"], perc, gyro)

            near_stop_box = False
            if self.hint_applied and not self._qr_wait_done and self._qr_wait_duration > 0.0:
                if self.vision_v2 and self._bottom_entry_dist is not None:
                    near_stop_box = (self.dist_m - self._bottom_entry_dist) >= (self._qr_stop_dist_bottom - 0.14)
                else:
                    near_stop_box = self.yaw_deg <= -266.0 and (self.dist_m - self._post_fog_entry_dist) >= (self._qr_stop_dist - 0.14)

            if near_stop_box:
                self.state = "QR_WAIT"
                self._qr_wait_elapsed = 0.0
                v_cmd = 0.16
                steer_cmd = self._heading_steer(-270.0, gyro, gain=0.05, kd_hp=0.12)
            elif perc.lane_valid:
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
            elif self.state == "OUTER_LOOP_POST_FOG":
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

        elif self.state == "SIDE_STOP":
            # v2 side-bay detour: pre-steered right arc into A/B, sim-time dwell 1.0 s (keeping
            # steer pre-angled for reverse arc exit), straight zero-steer settle, back onto branch.
            if self._side_phase == "pre_enter":
                v_cmd = 0.0
                steer_cmd = -self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.03 and telem.steer_rad <= -0.88 * self.max_steer_rad) or self._phase_timer_s >= 0.50:
                    self._side_phase = "enter"
                    self._side_start_yaw = self.yaw_deg
                    self._phase_timer_s = 0.0
            elif self._side_phase == "enter":
                v_cmd = 0.18 if self.vision_v2 else 0.22
                steer_cmd = -self.max_steer_rad
                arc_target = 54.0 if self.vision_v2 else 66.0
                if self.yaw_deg <= self._side_start_yaw - arc_target:
                    self._side_phase = "dwell"
                    self._side_elapsed = 0.0
                    v_cmd = 0.0
                    steer_cmd = -self.max_steer_rad if self.vision_v2 else 0.0
            elif self._side_phase == "dwell":
                v_cmd = 0.0
                steer_cmd = -self.max_steer_rad if self.vision_v2 else 0.0
                if abs(wheel_v) < 0.05:
                    self._side_elapsed += sim_dt
                dwell_target = 1.00 if self.vision_v2 else 0.90
                if self._side_elapsed >= dwell_target:
                    self._side_phase = "exit"
            elif self._side_phase == "exit":
                v_cmd = -0.16 if self.vision_v2 else -0.18
                steer_cmd = -self.max_steer_rad
                if self.yaw_deg >= self._side_start_yaw - 2.0:
                    if self.vision_v2:
                        self._side_phase = "pre_exit_straight"
                        self._phase_timer_s = 0.0
                        v_cmd = 0.0
                        steer_cmd = 0.0
                    else:
                        self._side_phase = "exit_straight"
                        self._side_exit_dist = self.dist_m
            elif self._side_phase == "pre_exit_straight":
                v_cmd = 0.0
                steer_cmd = 0.0
                self._phase_timer_s += sim_dt
                if abs(telem.steer_rad) < 0.08 or self._phase_timer_s >= 0.50:
                    self._side_phase = "exit_straight"
                    self._side_exit_dist = self.dist_m
                    self._phase_timer_s = 0.0
            else:
                v_cmd = -0.16 if self.vision_v2 else -0.18
                steer_cmd = 0.0
                straight_back = 0.20 if self._side_stop_target == "A" else (0.30 if self.vision_v2 else 0.32)
                if self.dist_m - self._side_exit_dist >= straight_back:
                    self._side_stop_done = True
                    self.state = "INNER_LOWER_AND_AB"
                    self._inner_phase = "vertical_ab"
                    self._vab_entry_dist = self.dist_m
                    self._vab_pre_steer = False
                    self._vab_commit_turn = False
                    self._filtered_err = 0.0
                    v_cmd = 0.0
                    steer_cmd = 0.0

        elif self.state == "INNER_LOWER_AND_AB":
            if self._inner_phase == "lower":
                v_cmd = self._adaptive_speed(sp["v_inner_lower_straight"], sp["v_inner_corner"], perc, gyro)
                if perc.lane_valid:
                    steer_cmd = self._steer_hp_damped(self._near_mid_error(perc), gyro, wheel_v, kp=1.55, kd_hp=0.20)
                else:
                    steer_cmd = 0.30
                if self.yaw_deg >= -438.0 and perc.far_valid and perc.far_lane_error > 0.08:
                    self._inner_phase = "vertical_ab"
                    self._vab_entry_dist = self.dist_m
                if self.yaw_deg >= -426.0:
                    self._inner_phase = "vertical_ab"
                    self._vab_entry_dist = self.dist_m
            elif self._inner_phase == "vertical_ab":
                if self.vision_v2:
                    if not self._vab_commit_turn and not self._vab_pre_steer:
                        if self._side_stop_target and not self._side_stop_done:
                            trigger_yaw = -391.0 if self._side_stop_target == "A" else -377.0
                            if self.yaw_deg >= trigger_yaw and self.yaw_deg > -430.0:
                                self.state = "SIDE_STOP"
                                self._side_phase = "pre_enter"
                                self._side_start_yaw = self.yaw_deg
                                self._side_elapsed = 0.0
                                self._phase_timer_s = 0.0
                                return CmdMsg(target_v_mps=0.0, target_steer_rad=-self.max_steer_rad, algo_fps_x10=fps_x10)
                        if self.yaw_deg >= -372.0:
                            # Straighten due North along vertical branch and detect top blue wall via near_right_edge
                            nr = perc.near_right_edge if perc.near_valid else 0.0
                            if perc.near_valid and perc.near_right_edge < 0.85:
                                target_yaw = -360.0 + _clamp(perc.near_lane_error * 18.0, -5.0, 5.0)
                            else:
                                target_yaw = -360.0
                            steer_cmd = self._heading_steer_damped(target_yaw, gyro, gain=0.055, kd=0.22)
                            v_cmd = 0.20 if (not perc.near_valid or nr < 0.45) else sp["v_vertical_ab"]
                            nr_trig = 0.24 if self.park_mode == "reverse" else 0.12
                            dist_fb = 1.05 if self.park_mode == "reverse" else 1.15
                            if self.yaw_deg >= -368.0 and (
                                (not perc.near_valid or nr <= nr_trig)
                                or (self.dist_m - self._vab_entry_dist) >= dist_fb
                            ):
                                self._vab_pre_steer = True
                                self._phase_timer_s = 0.0
                                v_cmd = 0.0
                                steer_cmd = self.max_steer_rad
                        else:
                            v_cmd = sp["v_vertical_ab"]
                            if perc.lane_valid:
                                nl = perc.near_left_edge if perc.near_valid else perc.road_left_edge
                                left_err = 0.08 - nl
                                steer_cmd = self._steer_hp_damped(left_err, gyro, wheel_v, kp=1.95, kd_hp=0.18)
                                if self.yaw_deg < -375.0 and nl < 0.04:
                                    steer_cmd = max(steer_cmd, 0.38)
                            else:
                                steer_cmd = 0.38
                    elif self._vab_pre_steer and not self._vab_commit_turn:
                        v_cmd = 0.0
                        steer_cmd = self.max_steer_rad
                        self._phase_timer_s += sim_dt
                        if (abs(wheel_v) < 0.03 and telem.steer_rad >= 0.88 * self.max_steer_rad) or self._phase_timer_s >= 0.50:
                            self._vab_commit_turn = True
                            self._phase_timer_s = 0.0
                    else:
                        v_cmd = 0.22
                        steer_cmd = self.max_steer_rad
                        if self.yaw_deg >= -272.5:
                            self.state = "PARKING_CORRIDOR"
                            self._vab_pre_steer = False
                            self._vab_commit_turn = False
                            self._corridor_entry_dist = self.dist_m
                            self._corridor_signs_seen = 0
                            self._sign_high = False
                            self._filtered_err = 0.0
                else:
                    v_cmd = sp["v_vertical_ab"]
                    if self.yaw_deg >= -352.5:
                        self._vab_commit_turn = True
                    if self._vab_commit_turn:
                        steer_cmd = self.max_steer_rad
                    elif perc.lane_valid:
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
            if perc.lane_valid:
                nr = perc.near_right_edge if perc.near_valid else perc.road_right_edge
                if self.vision_v2:
                    if nr >= 0.96:
                        steer_cmd = self._heading_steer_damped(-270.0, gyro, gain=0.055, kd=0.22)
                    else:
                        if self.park_mode == "reverse":
                            nr_target = 0.75
                            lat_yaw_offset = _clamp((nr_target - nr) * 80.0, -10.0, 10.0)
                        else:
                            nr_target = 0.55
                            lat_yaw_offset = _clamp((nr_target - nr) * 80.0, -7.0, 7.0)
                        steer_cmd = self._heading_steer_damped(-270.0 + lat_yaw_offset, gyro, gain=0.055, kd=0.22)
                else:
                    right_err = 0.42 - nr
                    steer_cmd = _clamp(
                        right_err * 1.15 + self._heading_steer(-270.0, gyro, 0.036, 0.12),
                        -0.42,
                        0.42,
                    )
            else:
                steer_cmd = self._heading_steer_damped(-270.0, gyro, gain=0.045, kd=0.20) if self.vision_v2 else self._heading_steer(-270.0, gyro)

            # Visual falling-edge pulse counter for bay signs (3 -> 2 -> 4 -> 1)
            if perc.bay_sign_right and not self._sign_high:
                self._sign_high = True
            elif not perc.bay_sign_right and self._sign_high:
                self._sign_high = False
                self._corridor_signs_seen += 1

            corr_d = self.dist_m - self._corridor_entry_dist
            target_d: float | None = self.BAY_TURN_DIST_M.get(self.target_bay, 0.55)
            if self.vision_v2:
                if self._v2_target_sign_anchored and self._v2_target_peak_dist is not None:
                    peak_corr_d = self._v2_target_peak_dist - self._corridor_entry_dist
                    w_pk = max(0.14, self._v2_target_peak_w)
                    yaw_bias_deg = _clamp(self._v2_target_peak_yaw + 270.0, -8.0, 8.0)
                    est_dx = 0.151 + 0.0585 / w_pk + 0.0055 * yaw_bias_deg
                    if self.park_mode == "reverse":
                        offset_from_peak = est_dx + 0.286
                    else:
                        offset_from_peak = max(0.0, est_dx - 0.356)
                    self._v2_turn_dist = peak_corr_d + offset_from_peak
                    target_d = self._v2_turn_dist
                elif self._v2_target_order is not None:
                    dist_by_order = (0.088, 0.328, 0.588, 0.838)
                    reverse_offset = 0.618 if self.park_mode == "reverse" else 0.0
                    target_d = dist_by_order[self._v2_target_order] + reverse_offset + 0.12
                else:
                    target_d = None
                crawling = (self._v2_target_peak_w >= 0.14 and not self._v2_target_sign_anchored) or (
                    self._v2_target_sign_anchored and target_d is not None and (target_d - corr_d) < 0.14
                )
                v_cmd = 0.15 if crawling else 0.24
            else:
                v_cmd = sp["v_corridor"]
            if target_d is not None and corr_d >= target_d:
                self.state = "TURN_INTO_BAY"
                self._turn_bay_start_yaw = self.yaw_deg
                self._turn_bay_phase = "align" if self.vision_v2 else "arc"
                self._phase_timer_s = 0.0

        elif self.state == "TURN_INTO_BAY":
            if self._turn_bay_phase == "align":
                v_cmd = 0.0
                steer_cmd = self.max_steer_rad
                self._phase_timer_s += sim_dt
                if (abs(wheel_v) < 0.025 and telem.steer_rad >= 0.90 * self.max_steer_rad) or self._phase_timer_s >= 0.60:
                    self._turn_bay_phase = "arc"
                    self._phase_timer_s = 0.0
            elif self._turn_bay_phase == "arc":
                if self.vision_v2 and self.park_mode == "reverse":
                    v_cmd = -0.16
                    steer_cmd = self.max_steer_rad
                    if self.yaw_deg <= -358.0:
                        self._turn_bay_phase = "straight_rev"
                        self._bay_straight_start_dist = self.dist_m
                        self._phase_timer_s = 0.0
                else:
                    v_cmd = 0.16 if self.vision_v2 else sp["v_bay_arc"]
                    steer_cmd = self.max_steer_rad  # CCW crisp left turn West -> South (R≈0.282m)
                    yaw_stop = -184.5 if self.vision_v2 else -186.5
                    if self.yaw_deg >= yaw_stop:
                        self.state = "PARKED_DWELL"
                        self._dwell_elapsed_s = 0.0
            elif self._turn_bay_phase == "straight_rev":
                if abs(telem.steer_rad) > 0.08 and self._phase_timer_s < 0.50:
                    v_cmd = 0.0
                    steer_cmd = 0.0
                    self._phase_timer_s += sim_dt
                    self._bay_straight_start_dist = self.dist_m
                else:
                    v_cmd = -0.12
                    err_deg = -360.0 - self.yaw_deg
                    steer_cmd = _clamp(-err_deg * 0.055 + 0.22 * gyro, -0.30, 0.30)
                    if (self.dist_m - self._bay_straight_start_dist) >= 0.082:
                        self.state = "PARKED_DWELL"
                        self._dwell_elapsed_s = 0.0
                        v_cmd = 0.0
                        steer_cmd = 0.0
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
            self._dwell_elapsed_s += sim_dt

        return CmdMsg(target_v_mps=v_cmd, target_steer_rad=steer_cmd, algo_fps_x10=fps_x10)
