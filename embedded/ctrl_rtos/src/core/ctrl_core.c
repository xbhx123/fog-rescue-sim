#include "ctrl_core.h"

#include <math.h>
#include <string.h>

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float approachf(float cur, float tgt, float max_step) {
    float diff = tgt - cur;
    if (diff > max_step) return cur + max_step;
    if (diff < -max_step) return cur - max_step;
    return tgt;
}

void ctrl_core_init(ctrl_state_t *st, uint32_t now_ms) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->params.max_fwd_v_mps = 2.20f;
    st->params.max_rev_v_mps = -0.80f;
    st->params.max_steer_rad = 23.79f * (3.14159265358979f / 180.0f);
    st->params.max_dv_per_step = 0.05f;       /* 5.0 m/s^2 at 100 Hz */
    st->params.max_dsteer_per_step = 0.077f;  /* S-U400 ~441 deg/s at 100 Hz */
    st->params.tof_estop_dist_m = 0.14f;
    st->params.watchdog_timeout_ms = 500U;
    st->params.telem_period_ms = 20U;         /* 50 Hz telemetry */
    st->last_cmd_ms = now_ms;
    st->last_telem_ms = now_ms;
    proto_parser_init(&st->parser);
}

void ctrl_core_on_link_bytes(ctrl_state_t *st, const uint8_t *buf, uint32_t len, uint32_t now_ms) {
    if (!st || !buf) return;
    proto_frame_t frame;
    for (uint32_t i = 0; i < len; ++i) {
        if (proto_parser_feed(&st->parser, buf[i], &frame)) {
            if (frame.type == PROTO_MSG_CMD && frame.len == sizeof(proto_cmd_t)) {
                proto_cmd_t cmd;
                memcpy(&cmd, frame.payload, sizeof(cmd));
                st->cmd_v_mps = clampf(cmd.target_v_mps, st->params.max_rev_v_mps,
                                       st->params.max_fwd_v_mps);
                st->cmd_steer_rad = clampf(cmd.target_steer_rad, -st->params.max_steer_rad,
                                           st->params.max_steer_rad);
                st->last_cmd_ms = now_ms;
                st->has_cmd = 1U;
                st->cmd_rx_count++;
            }
        }
    }
}

int ctrl_core_step(ctrl_state_t *st, const bsp_sensors_t *sensors, uint32_t now_ms,
                   bsp_actuators_t *out_act, uint8_t *out_telem_buf, uint32_t telem_cap,
                   uint32_t *out_telem_len) {
    if (!st || !sensors || !out_act) return -1;

    uint16_t flags = 0U;
    float desired_v = st->cmd_v_mps;
    float desired_steer = st->cmd_steer_rad;

    /* 1. Communication watchdog: stop safely if Linux algo node stops sending commands. */
    if (!st->has_cmd || (uint32_t)(now_ms - st->last_cmd_ms) > st->params.watchdog_timeout_ms) {
        desired_v = 0.0f;
        flags |= CTRL_FLAG_WATCHDOG_ESTOP;
    } else {
        flags |= CTRL_FLAG_ALGO_LINK_OK;
    }

    /* 2. Low-level ToF emergency braking on center beams [6..8]. */
    if (sensors->valid && desired_v > 0.0f) {
        float min_center = 99.0f;
        for (int b = 6; b <= 8; ++b) {
            if (sensors->tof_ranges_m[b] > 0.001f && sensors->tof_ranges_m[b] < min_center) {
                min_center = sensors->tof_ranges_m[b];
            }
        }
        if (min_center < st->params.tof_estop_dist_m) {
            desired_v = 0.0f;
            flags |= CTRL_FLAG_TOF_STOP;
        }
    }

    /* 3. Smooth slew-rate limit & output. */
    st->out_v_mps = approachf(st->out_v_mps, desired_v, st->params.max_dv_per_step);
    st->out_steer_rad = approachf(st->out_steer_rad, desired_steer, st->params.max_dsteer_per_step);
    if (fabsf(desired_v) < 1e-4f && fabsf(st->out_v_mps) < 0.03f) {
        st->out_v_mps = 0.0f;
    }
    st->ctrl_flags = flags;

    out_act->target_v_mps = st->out_v_mps;
    out_act->target_steer_rad = st->out_steer_rad;
    out_act->ctrl_flags = (uint8_t)(flags & 0xFFU);

    /* 4. Pack 50 Hz telemetry frame for Linux algo node. */
    if (out_telem_len) *out_telem_len = 0U;
    if (out_telem_buf && out_telem_len &&
        (uint32_t)(now_ms - st->last_telem_ms) >= st->params.telem_period_ms) {
        st->last_telem_ms = now_ms;
        proto_telem_t telem;
        memset(&telem, 0, sizeof(telem));
        telem.tick_ms = sensors->valid ? sensors->sim_time_ms : now_ms;
        telem.wheel_v_mps = sensors->valid ? sensors->wheel_speed_mps : st->out_v_mps;
        telem.steer_rad = sensors->valid ? sensors->steer_angle_rad : st->out_steer_rad;
        telem.yaw_rate_rad_s = sensors->imu_yaw_rate_rad_s;
        telem.pitch_deg = sensors->imu_pitch_deg;
        telem.roll_deg = sensors->imu_roll_deg;
        telem.accel_z_g = sensors->valid ? sensors->imu_accel_z_g : 1.0f;
        for (int i = 0; i < PROTO_TOF_BEAMS; ++i) {
            telem.tof_ranges_m[i] = sensors->valid ? sensors->tof_ranges_m[i] : 1.20f;
        }
        telem.ctrl_flags = (uint16_t)(flags | CTRL_FLAG_SIM_MODE);
        size_t n = proto_encode(PROTO_MSG_TELEM, st->tx_seq++, &telem, (uint8_t)sizeof(telem),
                                out_telem_buf, telem_cap);
        *out_telem_len = (uint32_t)n;
    }

    return 0;
}
