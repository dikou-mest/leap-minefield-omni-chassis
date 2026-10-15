#ifndef __APP_SYSTEM_H__
#define __APP_SYSTEM_H__

#include "common_typedef.h"
#include "hal_adc.h"
#include "hal_ble.h"
#include "hal_can.h"
#include "hal_display.h"
#include "hal_encoder.h"
#include "hal_gpio.h"
#include "hal_motor.h"
#include "hal_flash.h"
#include "hal_protocol.h"
#include "mw_attitude.h"
#include "mw_interrupt.h"
#include "mw_kinematics.h"
#include "mw_motion.h"
#include "mw_pid.h"

// 全局系统状态变量
extern system_status_t g_sys_status;
extern motion_state_t motion_state;
extern pid_controller_t overall_pid;   // 底盘pid(兼容保留)
extern pid_controller_t overall_pid_x; // 底盘X轴位置/速度pid
extern pid_controller_t overall_pid_y; // 底盘Y轴位置/速度pid
extern pid_controller_t angle_pid;     // 角度环
extern pid_controller_t omega_pid;     // 角度环

extern pid_controller_t speed_pid_l; // 左轮轮速环
extern pid_controller_t speed_pid_r; // 左轮轮速环
extern pid_controller_t speed_pid_b; // 左轮轮速环

extern pid_controller_t angle2speed_pid_l; // 左轮轮速环
extern pid_controller_t angle2speed_pid_r; // 左轮轮速环
extern pid_controller_t angle2speed_pid_b; // 左轮轮速环

// pid参数
extern pid_value_t overall_pid_value;
extern pid_value_t angle_pid_value;
extern pid_value_t speed_pid_l_value;
extern pid_value_t speed_pid_r_value;
extern pid_value_t speed_pid_b_value;
extern pid_value_t angle2speed_pid_l_value;
extern pid_value_t angle2speed_pid_r_value;
extern pid_value_t angle2speed_pid_b_value;

// 队列定义
extern queue_t queue_x;
extern queue_t queue_y;

// 按键状态变量定义
extern key_state_enum key1_last_state, key1_state, key2_last_state, key2_state, key3_last_state, key3_state, key4_last_state, key4_state, key5_last_state, key5_state, key6_last_state, key6_state;

// 惯导场地定点坐标数组定义
#if POINT_NUM == 6
extern float point_x[6];
extern float point_y[6];
#elif POINT_NUM == 4
extern float point_x[4];
extern float point_y[4];
#endif


// 系统初始化
void system_init(void);

// 系统状态机更新(main内部的while循环中调用)
void system_update(void);

// 系统运行状态转换
void system_set_state(sys_state_t new_state);

// 系统获取当前状态
sys_state_t system_get_state(void);

#endif
