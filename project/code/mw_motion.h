// filepath: mw_motion.h
// 应用层运动控制模块 - 集成 CAN、运动学、PID 和电机驱动

#ifndef __MW_MOTION_H__
#define __MW_MOTION_H__

#include "common_typedef.h"

// ================================ 函数声明 ================================

// 初始化运动控制模块
void mw_motion_init(void);

// 紧急停止
void mw_motion_emergency_stop(void);

// 获取轮子速度 (从编码器读取)
void mw_motion_update_wheel_speed(void);

// 运动控制
void mw_motion_inertial_navigation(void);

#endif // __mw_MOTION_H__
