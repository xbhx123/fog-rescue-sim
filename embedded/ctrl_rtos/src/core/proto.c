#include "proto.h"

#include <string.h>

uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

size_t proto_encode(uint8_t type, uint16_t seq, const void *payload, uint8_t payload_len,
                    uint8_t *out_buf, size_t out_cap) {
    size_t total = (size_t)payload_len + 8U;
    if (!out_buf || out_cap < total || payload_len > PROTO_MAX_PAYLOAD) return 0;

    out_buf[0] = PROTO_SYNC_0;
    out_buf[1] = PROTO_SYNC_1;
    out_buf[2] = type;
    out_buf[3] = payload_len;
    out_buf[4] = (uint8_t)(seq & 0xFFU);
    out_buf[5] = (uint8_t)((seq >> 8) & 0xFFU);
    if (payload && payload_len > 0) {
        memcpy(&out_buf[6], payload, payload_len);
    }
    uint16_t crc = proto_crc16_ccitt(out_buf, 6U + (size_t)payload_len);
    out_buf[6U + payload_len] = (uint8_t)(crc & 0xFFU);
    out_buf[7U + payload_len] = (uint8_t)((crc >> 8) & 0xFFU);
    return total;
}

void proto_parser_init(proto_parser_t *p) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
    p->state = PROTO_ST_SYNC0;
}

int proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out_frame) {
    if (!p || !out_frame) return 0;

    switch (p->state) {
        case PROTO_ST_SYNC0:
            if (byte == PROTO_SYNC_0) p->state = PROTO_ST_SYNC1;
            break;
        case PROTO_ST_SYNC1:
            if (byte == PROTO_SYNC_1) {
                p->state = PROTO_ST_TYPE;
            } else if (byte != PROTO_SYNC_0) {
                p->state = PROTO_ST_SYNC0;
            }
            break;
        case PROTO_ST_TYPE:
            p->cur.type = byte;
            p->state = PROTO_ST_LEN;
            break;
        case PROTO_ST_LEN:
            if (byte > PROTO_MAX_PAYLOAD) {
                p->state = PROTO_ST_SYNC0;
            } else {
                p->cur.len = byte;
                p->state = PROTO_ST_SEQ0;
            }
            break;
        case PROTO_ST_SEQ0:
            p->cur.seq = byte;
            p->state = PROTO_ST_SEQ1;
            break;
        case PROTO_ST_SEQ1:
            p->cur.seq |= (uint16_t)byte << 8;
            p->idx = 0;
            p->state = (p->cur.len == 0) ? PROTO_ST_CRC0 : PROTO_ST_PAYLOAD;
            break;
        case PROTO_ST_PAYLOAD:
            p->cur.payload[p->idx++] = byte;
            if (p->idx >= p->cur.len) p->state = PROTO_ST_CRC0;
            break;
        case PROTO_ST_CRC0:
            p->crc_lo = byte;
            p->state = PROTO_ST_CRC1;
            break;
        case PROTO_ST_CRC1: {
            uint16_t rx_crc = (uint16_t)p->crc_lo | ((uint16_t)byte << 8);
            uint8_t tmp[6 + PROTO_MAX_PAYLOAD];
            tmp[0] = PROTO_SYNC_0;
            tmp[1] = PROTO_SYNC_1;
            tmp[2] = p->cur.type;
            tmp[3] = p->cur.len;
            tmp[4] = (uint8_t)(p->cur.seq & 0xFFU);
            tmp[5] = (uint8_t)((p->cur.seq >> 8) & 0xFFU);
            if (p->cur.len > 0) memcpy(&tmp[6], p->cur.payload, p->cur.len);
            uint16_t calc = proto_crc16_ccitt(tmp, 6U + (size_t)p->cur.len);
            p->state = PROTO_ST_SYNC0;
            if (rx_crc == calc) {
                p->rx_ok++;
                *out_frame = p->cur;
                return 1;
            } else {
                p->rx_bad_crc++;
            }
            break;
        }
    }
    return 0;
}
