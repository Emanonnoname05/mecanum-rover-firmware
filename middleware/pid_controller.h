#ifndef ROVER_PID_CONTROLLER_H
#define ROVER_PID_CONTROLLER_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float err_last;
    float err_prev;
    float output;
    float max_out;
} inc_pid_t;

void inc_pid_init(inc_pid_t *pid, float kp, float ki, float kd, float max_out);
float inc_pid_update(inc_pid_t *pid, float target, float measure);

/**
 * @brief IMU 外环航向纠偏：当目标角速度 wz==0 时锁定当前 Yaw 角，防止打滑跑偏
 */
float yaw_hold_correct(float target_yaw_deg, float current_yaw_deg, float kp_yaw);

#endif /* ROVER_PID_CONTROLLER_H */
