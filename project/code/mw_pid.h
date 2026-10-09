// filepath: middle_pid.h
// 中层 PID 速度控制器 - 闭环速度反馈控制

#ifndef __MW_PID_H__
#define __MW_PID_H__

#include "common_typedef.h"

// ================================ 函数声明 ================================

// 初始化 PID 控制器
// 参数:
//   - pid: PID 控制器结构体指针
//   - kp, ki, kd: PID 参数
//   - output_max, output_min: 输出限制范围
void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float output_max, float output_min);

// 计算 PID 输出
// 参数:
//   - pid: PID 控制器结构体指针
//   - target: 目标值
//   - current: 当前值
// 返回: PID 计算输出值
float pid_update(pid_controller_t *pid, float target, float current);

float pid_update_incremental(pid_controller_t *pid, float target, float current);
// 获取 PID 输出值
// 返回: 最后一次计算的输出值
float pid_get_output(pid_controller_t *pid);

// 重置 PID 控制器 (清除积分和微分项)
void pid_reset(pid_controller_t *pid);

// 设置 PID 参数
void pid_set_params(pid_controller_t *pid, float kp, float ki, float kd);


#endif // __MIDDLE_PID_H__
