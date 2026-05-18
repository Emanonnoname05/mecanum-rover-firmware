#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "freertos_tasks.h"
#include "comm_protocol.h"
#include "mecanum_kinematics.h"

static int16_t s_pwm[4] = {0};
static void sim_pwm(uint8_t idx, int16_t duty) { s_pwm[idx] = duty; }
static int32_t sim_enc(uint8_t idx) { (void)idx; return 100; }
static float sim_yaw(void) { return 0.0f; }

int main(void) {
    chassis_hal_t hal = { sim_pwm, sim_enc, sim_yaw, NULL, NULL };
    rover_app_init(&hal);

    /* 下发横移指令 vy = 0.8 m/s，校验封包拆包与四轮逆解输出 */
    chassis_twist_t cmd = { 0.0f, 0.8f, 0.0f };
    uint8_t pkt[32];
    size_t len = proto_pack_frame(1U, CMD_SET_VEL, (const uint8_t *)&cmd, sizeof(cmd), pkt);
    rover_comm_parse_step(pkt, (int)len);
    rover_control_step_10ms();

    /* 左前/右后向相反方向转动，右前/左后同向，验证麦轮横移力矩 */
    assert(s_pwm[0] < 0 && s_pwm[1] > 0 && s_pwm[2] > 0 && s_pwm[3] < 0);
    printf("All mecanum-rover-firmware tests passed!\n");
    return 0;
}
