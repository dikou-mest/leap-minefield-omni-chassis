#include "mw_attitude.h"
#include <math.h>

// 陀螺仪 Z 轴偏置估计（deg/s）
static float gyro_z_bias = 0.0f;
static float err_z = 0;

// 卡尔曼滤波
static kalman_gyro_t kalman_gyro_z = {0};
static uint8 kalman_initialized = 0;

// 返回参数     uint8           1-初始化失败 0-初始化成功
int8 IMU_Init(void)
{
    return imu660ra_init();
}

float IMU_Check(void)
{
    int sum_z = 0;
    for (int i = 0; i < 1000; i++)
    {
        imu660ra_get_gyro();
        sum_z += imu660ra_gyro_z;
    }
    err_z = sum_z / 500.0000;
    return err_z;
}

/**
 * @brief 基于陀螺仪和加速度计数据的偏航角积分更新函数（优化版本）
 *
 * 该函数通过融合 IMU 的陀螺仪和加速度计数据，计算并更新载体的偏航角（yaw angle）。
 * 包含陀螺仪零偏估计和补偿功能，在静止状态下自动更新 Z 轴陀螺仪偏置。
 *
 * @param imu IMU 传感器数据指针，包含三轴陀螺仪和三轴加速度计原始数据
 *            - gyro_x/y/z: 陀螺仪三轴原始数据（单位：deg/s）
 *            - accel_x/y/z: 加速度计三轴原始数据
 * @param dt 积分时间步长（单位：秒），必须为正数
 *
 * @return float 更新后的偏航角角度值（单位：弧度）
 *         返回 -1 表示参数错误（imu 为空指针或 dt 非正数）
 *
 * @note 函数内部使用静态变量 z_angle 保存累积的偏航角
 *       静止检测条件：加速度接近 1g 且 XY 轴角速度小于 1 rad/s
 */
float attitude_update_quat_yaw_integrate_optimized(sensor_imu_t *imu, float *z_omega, float dt)
{
    static float z_angle = 0;
    if (imu == NULL || dt <= 0.0f)
        return -1;

    if (!kalman_initialized)
    {
        kalman_gyro_init(&kalman_gyro_z, 0.001f, 1.0f);
        kalman_initialized = 1;
    }

    float gx = imu660ra_gyro_transition(imu->gyro_x);
    float gy = imu660ra_gyro_transition(imu->gyro_y);
    float gz = imu660ra_gyro_transition(imu->gyro_z);

    float ax = imu660ra_acc_transition(imu->accel_x);
    float ay = imu660ra_acc_transition(imu->accel_y);
    float az = imu660ra_acc_transition(imu->accel_z);

    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (acc_norm > 0)
    {
        ax /= acc_norm;
        ay /= acc_norm;
        az /= acc_norm;
    }

    float acc_g = acc_norm;
    if (fabsf(acc_g - 1.0f) < 0.10f && fabsf(gx) < 1.0f && fabsf(gy) < 1.0f)
    {
        z_angle = kalman_gyro_filter(&kalman_gyro_z, gz, dt);
        gyro_z_bias = kalman_gyro_get_bias(&kalman_gyro_z);
    }
    else
    {
        z_angle += (gz - gyro_z_bias) * dt;
    }

    gz -= gyro_z_bias;
    *z_omega = gz;
    return z_angle;
}

void kalman_gyro_init(kalman_gyro_t *kalman, float q, float r)
{
    kalman->x = 0.0f;             // 初始状态估计为 0
    kalman->p = 1.0f;             // 初始误差协方差
    kalman->q = q;                // 过程噪声协方差
    kalman->r = r;                // 测量噪声协方差
    kalman->k = 0.0f;             // 初始卡尔曼增益为 0
    kalman->last_angle = 0.0f;    // 初始角度为 0
    kalman->bias_estimate = 0.0f; // 初始零偏估计为 0
}

/**
 * @brief 陀螺仪卡尔曼滤波函数 - 用于融合陀螺仪数据估计角度和零偏
 *
 * 该函数实现了一个简化的 2 状态卡尔曼滤波器，状态变量为角度和陀螺仪零偏。
 * 通过预测和更新两个阶段，最优估计真实角度并在线估计陀螺仪零偏。
 *
 * @param kalman 卡尔曼滤波器状态结构体指针，包含：
 *               - x: 当前角度估计值
 *               - p: 误差协方差
 *               - q: 过程噪声协方差
 *               - r: 测量噪声协方差
 *               - k: 卡尔曼增益（输出）
 *               - last_angle: 上一时刻的角度估计
 *               - bias_estimate: 陀螺仪零偏估计值
 * @param gyro_z 当前时刻陀螺仪 Z 轴角速度测量值（rad/s 或 deg/s）
 * @param dt 时间间隔（秒），必须大于 0
 *
 * @return float 滤波后的角度估计值
 *
 * @note 如果 kalman 指针为空或 dt 非法，返回 0.0f
 */
float kalman_gyro_filter(kalman_gyro_t *kalman, float gyro_z, float dt)
{
    if (kalman == NULL || dt <= 0.0f)
        return 0.0f;

    // ==================== 预测阶段 ====================

    // 状态预测：使用陀螺仪数据预测下一时刻的角度
    // angle_pred = last_angle + (gyro_z - bias_estimate) * dt
    float angle_pred = kalman->last_angle + (gyro_z - kalman->bias_estimate) * dt;
    float bias_pred = kalman->bias_estimate; // 假设零偏不变

    // 协方差预测：P = A * P * A^T + Q
    // 简化为 2x2 矩阵运算
    float p00_pred = kalman->p + kalman->q; // P[0][0] 的预测
    // float p01_pred = kalman->p;             // P[0][1] 的预测（简化）
    float p10_pred = kalman->p;             // P[1][0] 的预测（简化）
    // float p11_pred = kalman->p + kalman->q; // P[1][1] 的预测

    // ==================== 更新阶段 ====================

    // 计算卡尔曼增益：K = P * H^T * (H * P * H^T + R)^(-1)
    // 由于 H = [1, 0]，简化为：
    float s = p00_pred + kalman->r; // 新息协方差 S = H * P * H^T + R
    float k0 = p00_pred / s;        // K[0] = P[0][0] / S
    float k1 = p10_pred / s;        // K[1] = P[1][0] / S

    // 角度观测值（这里直接用预测值作为"观测"，因为陀螺仪提供的是角速度）
    float z_observed = angle_pred;

    // 状态更新：x = x_pred + K * (z - H * x_pred)
    float innovation = z_observed - angle_pred; // 新息
    kalman->x = angle_pred + k0 * innovation;
    kalman->bias_estimate = bias_pred + k1 * innovation;

    // 协方差更新：P = (I - K * H) * P
    kalman->p = (1.0f - k0) * p00_pred;

    // 保存状态用于下一次迭代
    kalman->last_angle = kalman->x;
    kalman->k = k0; // 保存卡尔曼增益用于调试

    return kalman->x;
}

/**
 * @brief 获取卡尔曼滤波器的陀螺仪零偏估计值
 *
 * @param kalman 指向卡尔曼滤波器状态结构体的指针
 * @return float 陀螺仪零偏估计值，如果输入指针为 NULL 则返回 0.0f
 */
float kalman_gyro_get_bias(kalman_gyro_t *kalman)
{
    if (kalman == NULL)
        return 0.0f;
    return kalman->bias_estimate;
}
