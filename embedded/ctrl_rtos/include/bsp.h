#ifndef BSP_H_
#define BSP_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_TOF_BEAMS 15

typedef struct {
    uint32_t sim_time_ms;
    float wheel_speed_mps;
    float steer_angle_rad;
    float imu_yaw_rate_rad_s;
    float imu_pitch_deg;
    float imu_roll_deg;
    float imu_accel_z_g;
    float tof_ranges_m[BSP_TOF_BEAMS];
    uint8_t flags;
    uint8_t valid;
} bsp_sensors_t;

typedef struct {
    float target_v_mps;
    float target_steer_rad;
    uint8_t ctrl_flags;
} bsp_actuators_t;

typedef struct {
    const char *sim_host;
    uint16_t sim_port;
    const char *link_uri; /* e.g. "tcp://127.0.0.1:9100" or "serial:///tmp/vtty_ctrl" */
} bsp_config_t;

int bsp_init(const bsp_config_t *cfg);
void bsp_deinit(void);

int bsp_read_sensors(bsp_sensors_t *out);
int bsp_write_actuators(const bsp_actuators_t *act);

/* Non-blocking byte stream to/from Linux+DL algorithm node (UART or TCP). */
int bsp_link_read(uint8_t *buf, size_t max_len);
int bsp_link_write(const uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_H_ */
