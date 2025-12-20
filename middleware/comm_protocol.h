#ifndef ROVER_COMM_PROTOCOL_H
#define ROVER_COMM_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define PROTO_MAX_PAYLOAD 64U

typedef enum {
    CMD_SET_VEL   = 0x01, /**< 上位机下发 (vx, vy, wz) */
    CMD_ODOM_PUB  = 0x02, /**< 下位机 50Hz 上报实测里程计 */
    CMD_SET_PID   = 0x03, /**< 在线整定 PID 参数 */
    CMD_TELEMETRY = 0x04  /**< 四轮转速实时波形上报 */
} proto_cmd_t;

typedef struct {
    uint8_t seq;
    uint8_t cmd;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

typedef struct {
    uint8_t state;
    uint8_t seq;
    uint8_t cmd;
    uint8_t expected_len;
    uint8_t idx;
    uint8_t raw_buf[PROTO_MAX_PAYLOAD + 8U];
} proto_parser_t;

void proto_parser_init(proto_parser_t *p);
int proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out_frame);
size_t proto_pack_frame(uint8_t seq, uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t *out_buf);

#endif /* ROVER_COMM_PROTOCOL_H */
