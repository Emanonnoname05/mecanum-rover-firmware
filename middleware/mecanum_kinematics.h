#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H

typedef struct {
    float vx; /**< 前进线速度 (m/s) */
    float vy; /**< 向左横移线速度 (m/s) */
    float wz; /**< 逆时针自转角速度 (rad/s) */
} chassis_twist_t;

typedef struct {
    float fl; /**< 左前轮线速度 (m/s) */
    float fr; /**< 右前轮线速度 (m/s) */
    float rl; /**< 左后轮线速度 (m/s) */
    float rr; /**< 右后轮线速度 (m/s) */
} wheel_speeds_t;

/**
 * @brief 逆运动学：将车体目标速度分解为四个麦轮目标线速度
 * @param k_geom 半轴距 L + 半轮距 W (单位: m)
 */
void mecanum_inverse(const chassis_twist_t *twist, float k_geom, wheel_speeds_t *out_wheels);

/**
 * @brief 正运动学：由四个编码器实测轮速合成车体实际运动速度（里程计上报）
 */
void mecanum_forward(const wheel_speeds_t *wheels, float k_geom, chassis_twist_t *out_twist);

#endif /* MECANUM_KINEMATICS_H */
