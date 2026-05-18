#include "freertos_tasks.h"
#include "ring_buffer.h"
#include "comm_protocol.h"
#include "mecanum_kinematics.h"
#include "pid_controller.h"
#include "esp32_wireless.h"
#include <string.h>

static const chassis_hal_t *s_hal = NULL;
static robot_params_t s_params;
static ring_buffer_t s_rx_rb;
static proto_parser_t s_parser;
static inc_pid_t s_wheel_pid[4];
static chassis_twist_t s_cmd_twist = {0};
static float s_yaw_ref = 0.0f;
static uint8_t s_yaw_locked = 0U;
static uint8_t s_tick_div = 0U;
static uint8_t s_seq = 0U;

void rover_app_init(const chassis_hal_t *hal) {
    s_hal = hal;
    robot_params_load_defaults(&s_params);
    rb_init(&s_rx_rb);
    proto_parser_init(&s_parser);
    for (int i = 0; i < 4; i++) {
        inc_pid_init(&s_wheel_pid[i], s_params.wheel_kp, s_params.wheel_ki, s_params.wheel_kd, 1000.0f);
    }
}

void rover_comm_parse_step(const uint8_t *rx_bytes, int len) {
    if (len > 0) {
        rb_push_block(&s_rx_rb, rx_bytes, (size_t)len);
    }
    uint8_t b;
    proto_frame_t frame;
    while (rb_pop_byte(&s_rx_rb, &b) == 0) {
        if (proto_parser_feed(&s_parser, b, &frame) == 1) {
            if (frame.cmd == CMD_SET_VEL && frame.len == sizeof(chassis_twist_t)) {
                memcpy(&s_cmd_twist, frame.payload, sizeof(chassis_twist_t));
                s_yaw_locked = 0U;
            } else if (frame.cmd == CMD_SET_PID && frame.len == 12U) {
                float p[3];
                memcpy(p, frame.payload, 12U);
                robot_params_update_pid(&s_params, p[0], p[1], p[2]);
                for (int i = 0; i < 4; i++) {
                    s_wheel_pid[i].kp = p[0];
                    s_wheel_pid[i].ki = p[1];
                    s_wheel_pid[i].kd = p[2];
                }
            }
        }
    }
}

void rover_control_step_10ms(void) {
    if (s_hal == NULL) return;
    /* 在 FreeRTOS 中本函数由 vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10)) 精准触发 */
    chassis_twist_t eff_twist = s_cmd_twist;
    float yaw_now = s_hal->get_imu_yaw_deg();
    if (eff_twist.wz > -0.01f && eff_twist.wz < 0.01f) {
        if (!s_yaw_locked) {
            s_yaw_ref = yaw_now;
            s_yaw_locked = 1U;
        }
        eff_twist.wz += yaw_hold_correct(s_yaw_ref, yaw_now, s_params.yaw_hold_kp);
    }

    wheel_speeds_t targets;
    mecanum_inverse(&eff_twist, s_params.geom_k_m, &targets);

    float tgt_arr[4] = {targets.fl, targets.fr, targets.rl, targets.rr};
    float mea_arr[4] = {0};
    for (uint8_t i = 0; i < 4U; i++) {
        int32_t d = s_hal->get_encoder_delta(i);
        mea_arr[i] = (float)d * 0.002f; /* 示例比例换算 m/s */
        float pwm = inc_pid_update(&s_wheel_pid[i], tgt_arr[i], mea_arr[i]);
        s_hal->set_motor_pwm(i, (int16_t)pwm);
    }

    /* 50Hz 上报里程计与无线遥测 (每 2 个 10ms 周期执行 1 次) */
    if (++s_tick_div >= 2U) {
        s_tick_div = 0U;
        wheel_speeds_t w_mea = {mea_arr[0], mea_arr[1], mea_arr[2], mea_arr[3]};
        chassis_twist_t odom;
        mecanum_forward(&w_mea, s_params.geom_k_m, &odom);
        uint8_t out_pkt[48];
        size_t n = proto_pack_frame(s_seq++, CMD_ODOM_PUB, (const uint8_t *)&odom, sizeof(odom), out_pkt);
        if (s_hal->uart_send) s_hal->uart_send(out_pkt, n);
        wireless_send_wheel_telemetry(s_hal, s_seq, tgt_arr, mea_arr);
    }
}
