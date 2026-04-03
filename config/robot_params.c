#include "robot_params.h"

void robot_params_load_defaults(robot_params_t *p) {
    p->geom_k_m = 0.245f;
    p->wheel_kp = 180.0f;
    p->wheel_ki = 22.0f;
    p->wheel_kd = 4.5f;
    p->yaw_hold_kp = 0.045f;
}

void robot_params_update_pid(robot_params_t *p, float kp, float ki, float kd) {
    p->wheel_kp = kp;
    p->wheel_ki = ki;
    p->wheel_kd = kd;
    /* 实机环境中此处同步写入内部 Flash 参数区实现掉电保存 */
}
