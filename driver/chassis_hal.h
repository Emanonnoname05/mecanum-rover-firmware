#ifndef CHASSIS_HAL_H
#define CHASSIS_HAL_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief 板级驱动层 (BSP) 统一抽象接口：通过函数指针隔离 STM32 / ESP32 硬件依赖
 *        使上层运动解算与控制逻辑可无缝复用到其他差速/全向底盘样机
 */
typedef struct {
    void (*set_motor_pwm)(uint8_t wheel_idx, int16_t pwm_duty);
    int32_t (*get_encoder_delta)(uint8_t wheel_idx);
    float (*get_imu_yaw_deg)(void);
    int (*uart_send)(const uint8_t *buf, size_t len);
    int (*wireless_send)(const uint8_t *buf, size_t len);
} chassis_hal_t;

#endif /* CHASSIS_HAL_H */
