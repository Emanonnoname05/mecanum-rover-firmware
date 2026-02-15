#include "pid_controller.h"

void inc_pid_init(inc_pid_t *pid, float kp, float ki, float kd, float max_out) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->err_last = 0.0f;
    pid->err_prev = 0.0f;
    pid->output = 0.0f;
    pid->max_out = max_out;
}

float inc_pid_update(inc_pid_t *pid, float target, float measure) {
    float err = target - measure;
    float delta_u = pid->kp * (err - pid->err_last)
                  + pid->ki * err
                  + pid->kd * (err - 2.0f * pid->err_last + pid->err_prev);

    pid->err_prev = pid->err_last;
    pid->err_last = err;
    pid->output += delta_u;

    if (pid->output > pid->max_out) pid->output = pid->max_out;
    if (pid->output < -pid->max_out) pid->output = -pid->max_out;
    return pid->output;
}

float yaw_hold_correct(float target_yaw_deg, float current_yaw_deg, float kp_yaw) {
    float diff = target_yaw_deg - current_yaw_deg;
    /* 处理 -180 ~ +180 过零跳变 */
    while (diff > 180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    return diff * kp_yaw;
}
