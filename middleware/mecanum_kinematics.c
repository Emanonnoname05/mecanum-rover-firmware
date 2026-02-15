#include "mecanum_kinematics.h"

void mecanum_inverse(const chassis_twist_t *twist, float k_geom, wheel_speeds_t *out_wheels) {
    float vx = twist->vx;
    float vy = twist->vy;
    float w_term = k_geom * twist->wz;

    out_wheels->fl = vx - vy - w_term;
    out_wheels->fr = vx + vy + w_term;
    out_wheels->rl = vx + vy - w_term;
    out_wheels->rr = vx - vy + w_term;
}

void mecanum_forward(const wheel_speeds_t *wheels, float k_geom, chassis_twist_t *out_twist) {
    out_twist->vx = 0.25f * (wheels->fl + wheels->fr + wheels->rl + wheels->rr);
    out_twist->vy = 0.25f * (-wheels->fl + wheels->fr + wheels->rl - wheels->rr);
    out_twist->wz = (k_geom > 1e-4f)
        ? (0.25f * (-wheels->fl + wheels->fr - wheels->rl + wheels->rr) / k_geom)
        : 0.0f;
}
