#ifndef CTRL_CORE_H_
#define CTRL_CORE_H_

#include <stdint.h>

#include "bsp.h"
#include "proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float max_fwd_v_mps;
    float max_rev_v_mps;
    float max_steer_rad;
    float max_dv_per_step;
    float max_dsteer_per_step;
    float tof_estop_dist_m;
    uint32_t watchdog_timeout_ms;
    uint32_t telem_period_ms;
} ctrl_params_t;

typedef struct {
    ctrl_params_t params;
    proto_parser_t parser;

    float cmd_v_mps;
    float cmd_steer_rad;
    uint32_t last_cmd_ms;
    uint8_t has_cmd;

    float out_v_mps;
    float out_steer_rad;
    uint16_t ctrl_flags;

    uint16_t tx_seq;
    uint32_t last_telem_ms;
    uint32_t cmd_rx_count;
} ctrl_state_t;

void ctrl_core_init(ctrl_state_t *st, uint32_t now_ms);

/* Feed incoming bytes from Linux+DL algorithm node. */
void ctrl_core_on_link_bytes(ctrl_state_t *st, const uint8_t *buf, uint32_t len, uint32_t now_ms);

/* Run one control tick (e.g. 100 Hz). Produces actuator outputs and optional telemetry packet. */
int ctrl_core_step(ctrl_state_t *st, const bsp_sensors_t *sensors, uint32_t now_ms,
                   bsp_actuators_t *out_act, uint8_t *out_telem_buf, uint32_t telem_cap,
                   uint32_t *out_telem_len);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_CORE_H_ */
