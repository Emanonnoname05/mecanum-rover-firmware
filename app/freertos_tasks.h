#ifndef FREERTOS_TASKS_H
#define FREERTOS_TASKS_H

#include "chassis_hal.h"
#include "robot_params.h"

void rover_app_init(const chassis_hal_t *hal);
void rover_control_step_10ms(void);
void rover_comm_parse_step(const uint8_t *rx_bytes, int len);

#endif /* FREERTOS_TASKS_H */
