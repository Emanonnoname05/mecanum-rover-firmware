#ifndef ROBOT_PARAMS_H
#define ROBOT_PARAMS_H

typedef struct {
    float geom_k_m;       /**< 半轴距 + 半轮距 (L+W) */
    float wheel_kp;
    float wheel_ki;
    float wheel_kd;
    float yaw_hold_kp;
} robot_params_t;

void robot_params_load_defaults(robot_params_t *p);
void robot_params_update_pid(robot_params_t *p, float kp, float ki, float kd);

#endif /* ROBOT_PARAMS_H */
