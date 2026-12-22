/*
 * Board-neutral MCU entry point.
 *
 * The production project can replace this file with the SDK startup/task
 * entry while keeping ctrl_core.c and proto.c unchanged.
 */

#include "bsp.h"
#include "ctrl_core.h"
#include "osal.h"

int main(void) {
    bsp_config_t cfg = {0};
    if (bsp_init(&cfg) != 0) {
        return 1;
    }

    ctrl_state_t state;
    ctrl_core_init(&state, osal_now_ms());
    uint8_t rx_buf[256];
    uint8_t telem_buf[160];

    for (;;) {
        uint32_t now_ms = osal_now_ms();
        int received = bsp_link_read(rx_buf, sizeof(rx_buf));
        if (received > 0) {
            ctrl_core_on_link_bytes(&state, rx_buf, (uint32_t)received, now_ms);
        }

        bsp_sensors_t sensors;
        bsp_actuators_t actuators;
        uint32_t telem_len = 0U;
        bsp_read_sensors(&sensors);
        ctrl_core_step(
            &state,
            &sensors,
            now_ms,
            &actuators,
            telem_buf,
            sizeof(telem_buf),
            &telem_len
        );
        bsp_write_actuators(&actuators);
        if (telem_len > 0U) {
            bsp_link_write(telem_buf, telem_len);
        }
        osal_sleep_ms(10U);
    }
}
