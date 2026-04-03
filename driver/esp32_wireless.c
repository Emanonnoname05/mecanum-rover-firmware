#include "esp32_wireless.h"
#include "comm_protocol.h"
#include <stdio.h>

void wireless_send_wheel_telemetry(const chassis_hal_t *hal, uint8_t seq,
                                   const float targets[4], const float measures[4]) {
    if (hal == NULL || hal->wireless_send == NULL) return;
    float payload[8] = {
        targets[0], targets[1], targets[2], targets[3],
        measures[0], measures[1], measures[2], measures[3]
    };
    uint8_t frame[96];
    size_t n = proto_pack_frame(seq, CMD_TELEMETRY, (const uint8_t *)payload, sizeof(payload), frame);
    hal->wireless_send(frame, n);
}
