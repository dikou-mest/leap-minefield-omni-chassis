#ifndef __MW_ATTITUDE_H__
#define __MW_ATTITUDE_H__

#include "common_typedef.h"

int8 IMU_Init(void);

// 上电自检，估计陀螺初始零偏，返回 Z 轴初始偏置值 (rad/s)
float IMU_Check(void);

// 姿态重置，将偏航角与四元数归零，重新初始化零偏估计
void IMU_ReInit(void);

/**
 * @brief 姿态更新（四元数 Mahony + 轮速辅助偏航偏置估计）
 *
 * @param imu     IMU 传感器数据指针
 * @param z_omega 输出参数，修正后的 Z 轴角速度 (rad/s)
 * @param dt      采样周期 (s)
 * @return        当前偏航角 (rad)
 */
float attitude_update_quat_yaw_integrate_optimized(sensor_imu_t* imu, float* z_omega, float dt);

#endif