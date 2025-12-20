#include "comm_protocol.h"
#include <string.h>

enum {
    ST_HEAD1 = 0,
    ST_HEAD2,
    ST_LEN,
    ST_SEQ,
    ST_CMD,
    ST_PAYLOAD,
    ST_CRC_L,
    ST_CRC_H
};

static uint16_t calc_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8U; b++) {
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

void proto_parser_init(proto_parser_t *p) {
    if (p == NULL) return;
    memset(p, 0, sizeof(*p));
}

int proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out_frame) {
    if (p == NULL || out_frame == NULL) return 0;

    switch (p->state) {
        case ST_HEAD1:
            if (byte == 0xAAU) {
                p->raw_buf[0] = byte;
                p->state = ST_HEAD2;
            }
            break;

        case ST_HEAD2:
            if (byte == 0x55U) {
                p->raw_buf[1] = byte;
                p->state = ST_LEN;
            } else if (byte != 0xAAU) {
                p->state = ST_HEAD1;
            }
            break;

        case ST_LEN:
            if (byte <= PROTO_MAX_PAYLOAD) {
                p->expected_len = byte;
                p->raw_buf[2] = byte;
                p->state = ST_SEQ;
            } else {
                p->state = ST_HEAD1;
            }
            break;

        case ST_SEQ:
            p->seq = byte;
            p->raw_buf[3] = byte;
            p->state = ST_CMD;
            break;

        case ST_CMD:
            p->cmd = byte;
            p->raw_buf[4] = byte;
            p->idx = 0U;
            p->state = (p->expected_len > 0U) ? ST_PAYLOAD : ST_CRC_L;
            break;

        case ST_PAYLOAD:
            p->raw_buf[5U + p->idx] = byte;
            p->idx++;
            if (p->idx >= p->expected_len) {
                p->state = ST_CRC_L;
            }
            break;

        case ST_CRC_L:
            p->raw_buf[5U + p->expected_len] = byte;
            p->state = ST_CRC_H;
            break;

        case ST_CRC_H: {
            uint16_t rx_crc = (uint16_t)p->raw_buf[5U + p->expected_len] | ((uint16_t)byte << 8);
            uint16_t cal_crc = calc_crc16(p->raw_buf, (size_t)(5U + p->expected_len));
            p->state = ST_HEAD1;
            if (rx_crc == cal_crc) {
                out_frame->seq = p->seq;
                out_frame->cmd = p->cmd;
                out_frame->len = p->expected_len;
                if (p->expected_len > 0U) {
                    memcpy(out_frame->payload, &p->raw_buf[5], p->expected_len);
                }
                return 1; /* 完整合法帧就绪 */
            }
            return -1; /* CRC 校验失败丢弃 */
        }

        default:
            p->state = ST_HEAD1;
            break;
    }
    return 0;
}

size_t proto_pack_frame(uint8_t seq, uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t *out_buf) {
    if (out_buf == NULL || len > PROTO_MAX_PAYLOAD) return 0U;
    out_buf[0] = 0xAAU;
    out_buf[1] = 0x55U;
    out_buf[2] = len;
    out_buf[3] = seq;
    out_buf[4] = cmd;
    if (len > 0U && payload != NULL) {
        memcpy(&out_buf[5], payload, len);
    }
    uint16_t crc = calc_crc16(out_buf, (size_t)(5U + len));
    out_buf[5U + len] = (uint8_t)(crc & 0xFFU);
    out_buf[6U + len] = (uint8_t)(crc >> 8);
    return (size_t)(7U + len);
}
