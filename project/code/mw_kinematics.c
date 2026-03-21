/* 三轮全向轮（120度）逆/正运动学实现 */
#include "mw_kinematics.h"
#include <math.h>

// 轮子排列：假设 0 = 右前 (0°), 1 = 左前 (120°), 2 = 后 (240°)
// 轮子到质心的距离（占位，单位与速度比例对应）

void kinematics_inverse_triangle_optimized(double vx, double vy, double omega,
                                           double L, double r, double wheel_velocity[3])
{
    double max_abs_wheel_velocity = 0;
    float v0, v1, v2;
    // 预计算的正弦余弦值
    // sin(-60°) = -√3/2 ≈ -0.8660254, cos(-60°) = 1/2 = 0.5
    // sin(60°) = √3/2 ≈ 0.8660254, cos(60°) = 1/2 = 0.5
    // sin(180°) = 0, cos(180°) = -1

    static const double sin_vals[3] = {
        -0.8660254037844386, // 左前轮: sin(-60°)
        0.8660254037844386,  // 右前轮: sin(60°)
        0.0                  // 后轮: sin(180°)
    };

    static const double cos_vals[3] = {
        0.5, // 左前轮: cos(-60°)
        0.5, // 右前轮: cos(60°)
        -1.0 // 后轮: cos(180°)
    };

    v0 = sin_vals[0] * vx + cos_vals[0] * vy;
    v1 = sin_vals[1] * vx + cos_vals[1] * vy;
    v2 = sin_vals[2] * vx + cos_vals[2] * vy;

    float max_abs = fabsf(v0);
    if (fabsf(v1) > max_abs)
        max_abs = fabsf(v2);
    if (fabsf(v2) > max_abs)
        max_abs = fabsf(v2);

    if (max_abs >  motion_state.max_speed - 100)
    {
        float scale = ( motion_state.max_speed - 100) / max_abs;
        vx *= scale;
        vy *= scale;
    }

    // 计算轮子线速度
    for (uint8 i = 0; i < 3; i++)
    {
        // 注意：公式中是 -sinθ·vx
        // double wheel_linear_velocity =
        //     -sin_vals[i] * vx + cos_vals[i] * vy + L * omega;

        // wheel_velocity[i] = wheel_linear_velocity / r;
        wheel_velocity[i] = (sin_vals[i] * vx + cos_vals[i] * vy + L * omega);
        if (fabs(wheel_velocity[i]) > max_abs_wheel_velocity)
            max_abs_wheel_velocity = wheel_velocity[i];
    }
}

/**
 * @brief 完整的运动学逆解计算函数（毫米单位版本）
 *
 * 该函数执行完整的三轮全向移动平台运动学逆解计算，包括速度计算和速度限幅。
 * 首先调用优化版本计算三个轮子的理论速度，然后进行最大速度限制处理。
 * 所有输入参数均使用毫米单位制。
 *
 * @param vx 机器人线速度在 X 轴方向的分量（单位：mm/s）
 * @param vy 机器人线速度在 Y 轴方向的分量（单位：mm/s）
 * @param omega 机器人角速度（单位：rad/s）
 * @param L 机器人中心到各轮子的距离（单位：mm）    // 传入omega参数时使用改参数
 * @param r 轮子半径（单位：mm）    // 求解轮角速度时使用改参数
 * @param wheel_speeds 输出参数，存储三个轮子的目标速度（单位：mm/s），数组长度至少为 3
 * @param max_speed 轮子最大允许速度（单位：mm/s），用于速度限幅
 */
void kinematics_inverse_complete(double vx, double vy, double omega,
                                 double L, double r, double wheel_speeds[3],
                                 double max_speed)
{
    // 使用优化版本计算原始速度
    kinematics_inverse_triangle_optimized(vx, vy, omega, L, r, wheel_speeds);

    // 速度限幅
    for (int i = 0; i < 3; i++)
    {
        // 限幅
        if (wheel_speeds[i] > max_speed)
        {
            wheel_speeds[i] = max_speed;
        }
        else if (wheel_speeds[i] < -max_speed)
        {
            wheel_speeds[i] = -max_speed;
        }
    }
}

void temp(void)
{
    ;
}