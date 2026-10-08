// filepath: middle_pid.h
// 中层 PID 速度控制器 - 闭环速度反馈控制

#ifndef __MW_KINEMATICS_H__
#define __MW_KINEMATICS_H__

#include "common_typedef.h"


void kinematics_inverse_triangle_optimized(double vx, double vy, double omega, double L, double r, double wheel_velocity[3]);

void kinematics_inverse_complete(double vx, double vy, double omega, double L, double r, double wheel_speeds[3], double max_speed);

void kinematics_forward_triangle_optimized(const double wheel_speeds[3], double L, double* vx, double* vy, double* omega);

void kinematics_odometry_update(double vx, double vy, double angle, float dt);

void kinematics_overall_speed_limit(double vx, double vy);

#endif // __MW_KINEMATICS_H__