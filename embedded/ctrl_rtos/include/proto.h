#ifndef PROTO_H_
#define PROTO_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_SYNC_0 0xAAU
#define PROTO_SYNC_1 0x55U

#define PROTO_MSG_CMD   0x10U
#define PROTO_MSG_TELEM 0x20U

#define PROTO_TOF_BEAMS 15
#define PROTO_MAX_PAYLOAD 128

#define CTRL_FLAG_WATCHDOG_ESTOP (1U << 0)
#define CTRL_FLAG_TOF_STOP       (1U << 1)
#define CTRL_FLAG_ALGO_LINK_OK   (1U << 2)
#define CTRL_FLAG_SIM_MODE       (1U << 3)

#ifdef _MSC_VER
#pragma pack(push, 1)
#define CTRL_PACKED
#else
#define CTRL_PACKED __attribute__((packed))
#endif

typedef struct CTRL_PACKED {
    float target_v_mps;
    float target_steer_rad;
    uint16_t flags;
    uint16_t algo_fps_x10;
} proto_cmd_t; /* 12 bytes */

typedef struct CTRL_PACKED {
    uint32_t tick_ms;
    float wheel_v_mps;
    float steer_rad;
    float yaw_rate_rad_s;
    float pitch_deg;
    float roll_deg;
    float accel_z_g;
    float tof_ranges_m[PROTO_TOF_BEAMS];
    uint16_t ctrl_flags;
    uint16_t reserved;
} proto_telem_t; /* 92 bytes */

#ifdef _MSC_VER
#pragma pack(pop)
#endif

typedef struct {
    uint8_t type;
    uint8_t len;
    uint16_t seq;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

typedef enum {
    PROTO_ST_SYNC0 = 0,
    PROTO_ST_SYNC1,
    PROTO_ST_TYPE,
    PROTO_ST_LEN,
    PROTO_ST_SEQ0,
    PROTO_ST_SEQ1,
    PROTO_ST_PAYLOAD,
    PROTO_ST_CRC0,
    PROTO_ST_CRC1
} proto_state_t;

typedef struct {
    proto_state_t state;
    proto_frame_t cur;
    uint8_t idx;
    uint8_t crc_lo;
    uint32_t rx_ok;
    uint32_t rx_bad_crc;
} proto_parser_t;

uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len);

/* Encodes [0xAA, 0x55, type, len, seq_lo, seq_hi, payload..., crc_lo, crc_hi]. */
size_t proto_encode(uint8_t type, uint16_t seq, const void *payload, uint8_t payload_len,
                    uint8_t *out_buf, size_t out_cap);

void proto_parser_init(proto_parser_t *p);
/* Returns 1 when a complete CRC-valid frame has been written to *out_frame, else 0. */
int proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* PROTO_H_ */
