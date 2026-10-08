/* 电机控制封装（PWM） */
#ifndef _HAL_MOTOR_H_
#define _HAL_MOTOR_H_

#include "common_typedef.h"

void hal_motor_init(void);
void hal_motor_set_duty_left(int32 duty);   // duty 范围 -10000..10000
void hal_motor_set_duty_right(int32 duty);
void hal_motor_set_duty_back(int32 duty);

void hal_motor_stop_all(void);

#endif
