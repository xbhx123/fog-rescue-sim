/*
 * Real-car MCU BSP port template (STM32 / GD32 / CH32 / ESP32 / Loongson bare-metal).
 * Implement these 5 functions with your board's PWM/Encoder/I2C/UART-DMA drivers.
 * ctrl_core.c, proto.c, and main.c logic remain 100% identical.
 */

#include "bsp.h"

#if defined(TARGET_MCU_REAL)

int bsp_init(const bsp_config_t *cfg) {
    (void)cfg;
    /* TODO: init motor PWM, servo PWM, encoder timer, I2C IMU/ToF, UART DMA to Linux board. */
    return 0;
}

void bsp_deinit(void) {}

int bsp_read_sensors(bsp_sensors_t *out) {
    /* TODO: fill wheel_speed_mps from encoder, IMU gyro/pitch/roll/accel_z, and ToF ranges. */
    out->valid = 0;
    return 0;
}

int bsp_write_actuators(const bsp_actuators_t *act) {
    /* TODO: run motor velocity PID -> PWM duty, map target_steer_rad -> servo pulse width. */
    (void)act;
    return 0;
}

int bsp_link_read(uint8_t *buf, size_t max_len) {
    /* TODO: non-blocking read from UART RX ring buffer. */
    (void)buf;
    (void)max_len;
    return 0;
}

int bsp_link_write(const uint8_t *buf, size_t len) {
    /* TODO: non-blocking write to UART TX DMA. */
    (void)buf;
    (void)len;
    return 0;
}

#endif
