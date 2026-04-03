#ifndef ESP32_WIRELESS_H
#define ESP32_WIRELESS_H

#include "chassis_hal.h"

/**
 * @brief 将四轮目标转速与实测转速打包通过 ESP32 UDP/MQTT 链路无线遥测上报
 */
void wireless_send_wheel_telemetry(const chassis_hal_t *hal, uint8_t seq,
                                   const float targets[4], const float measures[4]);

#endif /* ESP32_WIRELESS_H */
