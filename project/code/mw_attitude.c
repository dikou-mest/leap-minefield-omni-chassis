#include "mw_attitude.h"
#include <math.h>
#include <stdbool.h>


/* ---------- 全局变量 ---------- */
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;   // 姿态四元数
static float integral_fbx = 0.0f, integral_fby = 0.0f;      // Mahony 积分项
static float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f;        // X/Y 轴陀螺仪零偏 (rad/s)
static float gyro_bias_z_static = 0.0f;                     // Z 轴陀螺仪零偏 (rad/s)

// 连续偏航角积分
static float continuous_yaw = 0.0f;       // 连续偏航角 (rad)
static float prev_wrapped_yaw = 0.0f;     // 上一次包裹后的偏航角 (rad)
static bool yaw_initialized = false;      // 偏航角初始化标志

// 卡尔曼滤波器估计 Z 轴陀螺仪零偏 (rad/s)
static float kf_bias_z = 0.0f;       // KF估计: z轴陀螺仪零偏
static float P_bias_z = 0.1f;        // 估计误差协方差
static float kf_initialized = 0;     // KF初始化标志

// 初始陀螺仪零偏 (来自 IMU_Check 校准结果: rad/s)
static float initial_gyro_bias_z = 0.0f;

// 锁定状态下的偏航角 (rad)
static float locked_yaw = 0.0f;
static bool yaw_locked = false;

// 静止时间累计，用于零偏估计和偏航角锁定
static float static_time = 0.0f;

// 编码器融合的偏航角 (rad)
#if USE_ENCODER_FOR_YAW_FUSION
static float encoder_yaw = 0.0f;
#endif

// Mahony 滤波增益
#define TWO_KP  (2.0f * 0.8f)    // 比例增益
#define TWO_KI  (2.0f * 0.010f)  // 积分增益

// 卡尔曼滤波器参数
#define Q_BIAS_Z  0.0001f    // 过程噪声 (陀螺仪零偏缓变)
#define R_BIAS_Z  0.005f      // 测量噪声 (陀螺仪原始数据噪声)

/* ---------- 快速平方根倒数 ---------- */
static inline float inv_sqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/* ---------- IMU 初始化与校准 ---------- */
int8 IMU_Init(void)
{
    return imu660ra_init();
}

float IMU_Check(void)
{
    int sum_z = 0;
    for (int i = 0; i < 200; i++)
    {
        imu660ra_get_gyro();
        sum_z += imu660ra_gyro_z;
        system_delay_ms(10);
    }
    float raw_mean = sum_z / 200.0f;
    // 将原始平均值转换为 rad/s，作为初始陀螺仪零偏
    initial_gyro_bias_z = imu660ra_gyro_transition(raw_mean) * (M_PI / 180.0f);
    return initial_gyro_bias_z;
}

void IMU_ReInit(void)
{
    // 1. 获取当前偏航角 (rad)
    float yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
        1.0f - 2.0f * (q2 * q2 + q3 * q3));

    // 2. 将四元数绕 Z 轴旋转 -yaw 以重置偏航
    float half_yaw = yaw * 0.5f;
    float cos_half = cosf(half_yaw);
    float sin_half = -sinf(half_yaw);

    // 3. 更新四元数
    float q0_old = q0, q1_old = q1, q2_old = q2, q3_old = q3;
    q0 = cos_half * q0_old - sin_half * q3_old;
    q1 = cos_half * q1_old - sin_half * q2_old;
    q2 = cos_half * q2_old + sin_half * q1_old;
    q3 = cos_half * q3_old + sin_half * q0_old;

    // 4. 归一化
    float norm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;

    // 5. 重置积分项和运动状态
    integral_fbx = 0.0f;
    integral_fby = 0.0f;
    motion_state.current_angle = 0.0f;

    // 6. 重置连续偏航角和初始化标志
    continuous_yaw = 0.0f;
    prev_wrapped_yaw = 0.0f;
    yaw_initialized = false;

    locked_yaw = 0.0f;

    // 7. 重置编码器偏航角
#if USE_ENCODER_FOR_YAW_FUSION
    encoder_yaw = 0.0f;
#endif
}

/**
 * @brief 姿态更新（四元数，Mahony + KF零偏估计 + 静止yaw锁定）
 *
 * 注意事项：
 * 静止判定条件：加速度模长接近1g（误差小于0.015g）且陀螺仪各轴补偿后输出小于0.03 rad/s (约1.7°/s)，
 *              MEMS陀螺仪零偏噪声较大，KF用于估计 Z 轴零偏以修正 gz_corr，避免长时间漂移。
 * 1. 静止时进行零偏估计和偏航角锁定。若静止时间超过阈值，则KF更新 Z 轴零偏，并将 gz_corr 置零，
 *    同时锁定当前偏航角，阻止偏航漂移。期间 Roll/Pitch 仍正常更新。
 * 2. 若检测到运动，则解除偏航锁定，正常进行偏航积分。
 * 3. IMU_ReInit 用于重置偏航，static_time 重累计。
 * 4. R_BIAS_Z 用于 KF 测量更新。
 *
 * @param imu    IMU 数据结构，包含加速度和陀螺仪原始值
 * @param z_omega   输出旋转角速度 (rad/s)
 * @param dt     采样周期 (s)
 * @return float 当前连续偏航角 (角度制)
 */
float attitude_update_quat_yaw_integrate_optimized(sensor_imu_t* imu, float* z_omega, float dt)
{
    if (imu == NULL || dt <= 0.0f) return 0.0f;

    /* --- 1. 读取并转换 IMU 数据 --- */
    // 陀螺仪：原始值转换为 rad/s
    float gx = imu660ra_gyro_transition(imu->gyro_x) * (M_PI / 180.0f);
    float gy = imu660ra_gyro_transition(imu->gyro_y) * (M_PI / 180.0f);
    float gz = imu660ra_gyro_transition(imu->gyro_z) * (M_PI / 180.0f);

    // 加速度：原始值转换为 g
    float ax = imu660ra_acc_transition(imu->accel_x);
    float ay = imu660ra_acc_transition(imu->accel_y);
    float az = imu660ra_acc_transition(imu->accel_z);

    float acc_mag = sqrtf(ax * ax + ay * ay + az * az);

    /* --- 2. 初始化陀螺仪零偏和KF --- */
    static bool is_first_run = true;
    if (is_first_run)
    {
        if (initial_gyro_bias_z != 0.0f) {
            // 使用 IMU_Check 得到的零偏
            gyro_bias_z_static = initial_gyro_bias_z;
            kf_bias_z = initial_gyro_bias_z;
            P_bias_z = 0.01f;  // 较小协方差，更信任初始值
        }
        else {
            // 否则用当前 gz 作为初始零偏
            gyro_bias_z_static = gz;
            kf_bias_z = gz;
            P_bias_z = 0.5f;   // 较大协方差，不确定性高
        }
        // 初始化 X/Y 轴零偏为当前值，后续通过低通更新
        gyro_bias_x = gx;
        gyro_bias_y = gy;
        kf_initialized = 1;
        is_first_run = false;
    }

    /* --- 3. 静止检测 --- */
    // 补偿零偏后的陀螺仪值
    float gz_compensated = gz - kf_bias_z;
    float gx_compensated = gx - gyro_bias_x;
    float gy_compensated = gy - gyro_bias_y;

    // 静止判定：加速度模长在 1g ± 0.015g 内，且补偿后的陀螺仪各轴均小于 0.03 rad/s (~1.7°/s)
    bool is_static_imu = (fabsf(acc_mag - 1.0f) < 0.015f) &&
        (fabsf(gx_compensated) < 0.03f) &&
        (fabsf(gy_compensated) < 0.03f) &&
        (fabsf(gz_compensated) < 0.03f);

#if USE_ENCODER_FOR_YAW_BIAS
    bool is_static_encoder = (fabsf(motion_state.wheel_spd_l) < 5) &&
        (fabsf(motion_state.wheel_spd_r) < 5);
#else
    bool is_static_encoder = true;
#endif

    bool is_static = is_static_imu && is_static_encoder;

    /* --- 4. Z轴陀螺仪零偏的KF估计 --- */
    //   卡尔曼滤波器估计 z 轴陀螺仪零偏 (rad/s)
    //   预测：零偏缓慢变化
    //   更新：静止时认为陀螺仪测量值 = 零偏 + 噪声
    if (is_static)
    {
        static_time += dt;
        // 需要静止至少 1.0s 才开始更新
        if (static_time >= 1.0f)
        {
            // --- X/Y轴零偏采用一阶低通滤波更新 ---
            gyro_bias_x += (gx - gyro_bias_x) * 0.005f;
            gyro_bias_y += (gy - gyro_bias_y) * 0.005f;

            // --- Z轴零偏使用卡尔曼滤波器更新 ---
            // Step 1 - 预测
            P_bias_z += Q_BIAS_Z;

            // Step 2 - 更新 (测量值 = 零偏真实值 + 噪声)
            float K = P_bias_z / (P_bias_z + R_BIAS_Z);
            kf_bias_z += K * (gz - kf_bias_z);
            P_bias_z = (1.0f - K) * P_bias_z;

            // 同步静态零偏
            gyro_bias_z_static = kf_bias_z;
        }
    }
    else
    {
        // 运动时：KF 只预测不更新，重置静止时间，解除偏航锁定
        static_time = 0.0f;
        P_bias_z += Q_BIAS_Z;
        if (P_bias_z > 1.0f) P_bias_z = 1.0f;
        // 解除 yaw 锁定
        yaw_locked = false;
    }

    /* --- 5. *z_omega 输出置零（本函数不使用） --- */
    if (z_omega != NULL) {
        *z_omega = 0.0f;
    }

    /* --- 6. Mahony 互补滤波：加速度修正 Roll/Pitch --- */
    float halfex = 0.0f;
    float halfey = 0.0f;

    if (fabsf(acc_mag - 1.0f) < 0.08f)
    {
        float recip_norm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recip_norm; ay *= recip_norm; az *= recip_norm;

        float halfvx = q1 * q3 - q0 * q2;
        float halfvy = q0 * q1 + q2 * q3;
        float halfvz = q0 * q0 - 0.5f + q3 * q3;

        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);

        // 积分项更新，并限幅
        integral_fbx += TWO_KI * halfex * dt;
        integral_fby += TWO_KI * halfey * dt;

        float max_int = 0.1f;
        if (integral_fbx > max_int)  integral_fbx = max_int;
        if (integral_fbx < -max_int) integral_fbx = -max_int;
        if (integral_fby > max_int)  integral_fby = max_int;
        if (integral_fby < -max_int) integral_fby = -max_int;
    }

    /* --- 7. 四元数更新：融合修正后的角速度 --- */
    float gx_corr = gx - gyro_bias_x + TWO_KP * halfex + integral_fbx;
    float gy_corr = gy - gyro_bias_y + TWO_KP * halfey + integral_fby;
    float gz_corr = gz - kf_bias_z;   // 使用KF估计的零偏进行补偿

    // 静止一段时间后，阻止偏航漂移：
    //   1. 将 gz_corr 置零，从而停止偏航角更新
    //   2. 锁定当前连续偏航角，防止因噪声累积而漂移
    if (is_static && static_time >= 0.5f) {
        gz_corr = 0.0f;
        if (!yaw_locked && yaw_initialized) {
            // 记录锁定时的偏航角
            locked_yaw = continuous_yaw;
            yaw_locked = true;
        }
    }

    // 保存经零偏补偿与静止锁定后的当前偏航角速度 (rad/s，负号与车体顺时针偏航正方向对齐)
    float measured_omega_z = -gz_corr;

    // 半角增量
    gx_corr *= 0.5f * dt;
    gy_corr *= 0.5f * dt;
    gz_corr *= 0.5f * dt;

    // 一阶龙格库塔法更新四元数
    float qa = q0, qb = q1, qc = q2, qd = q3;
    q0 += -qb * gx_corr - qc * gy_corr - qd * gz_corr;
    q1 += qa * gx_corr + qc * gz_corr - qd * gy_corr;
    q2 += qa * gy_corr - qb * gz_corr + qd * gx_corr;
    q3 += qa * gz_corr + qb * gy_corr - qc * gx_corr;

    // 归一化四元数
    float norm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;

    /* --- 8. 连续偏航角解算 --- */
    float wrapped_yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
        1.0f - 2.0f * (q2 * q2 + q3 * q3));

    if (!yaw_initialized)
    {
        continuous_yaw = wrapped_yaw;
        prev_wrapped_yaw = wrapped_yaw;
        yaw_initialized = true;
        // 若已处于锁定状态，则同步锁定偏航角
        if (yaw_locked) {
            locked_yaw = continuous_yaw;
        }
    }
    else
    {
        // 计算包裹角度的增量
        float delta = wrapped_yaw - prev_wrapped_yaw;
        if (delta > M_PI)       delta -= 2.0f * M_PI;
        else if (delta < -M_PI) delta += 2.0f * M_PI;

        // 偏航锁定处理：
        //   - 更新 prev_wrapped_yaw 以便下次计算 delta
        //   - 保持 continuous_yaw 不变，从而实现偏航冻结
        if (yaw_locked)
        {
            // 由于静止期间四元数可能因 Roll/Pitch 更新而产生微小偏航漂移，
            // 需要通过旋转四元数补偿掉该漂移，确保偏航角不变。
            float yaw_drift = wrapped_yaw - prev_wrapped_yaw;
            // 角度归一化
            if (yaw_drift > M_PI)       yaw_drift -= 2.0f * M_PI;
            else if (yaw_drift < -M_PI) yaw_drift += 2.0f * M_PI;

            if (fabsf(yaw_drift) > 1e-7f) {
                // 将四元数绕 Z 轴旋转 -yaw_drift 以抵消漂移
                float half_drift = -yaw_drift * 0.5f;
                float ch = cosf(half_drift);
                float sh = sinf(half_drift);
                float q0_t = q0, q1_t = q1, q2_t = q2, q3_t = q3;
                q0 = ch * q0_t - sh * q3_t;
                q1 = ch * q1_t - sh * q2_t;
                q2 = ch * q2_t + sh * q1_t;
                q3 = ch * q3_t + sh * q0_t;
                // 归一化
                norm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
                q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;
            }

            // 更新 prev_wrapped_yaw 为修正后的包裹角度，确保下次 delta 为零
            prev_wrapped_yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                1.0f - 2.0f * (q2 * q2 + q3 * q3));
            // continuous_yaw 保持不变
        }
        else
        {
            continuous_yaw += delta;
            prev_wrapped_yaw = wrapped_yaw;
        }
    }

    /* --- 9. 编码器偏航融合 (可选) --- */
    // 使用轮速编码器对偏航角进行校正，以减轻IMU漂移
    // 仅在轮子转动时融合
#if USE_ENCODER_FOR_YAW_FUSION
    encoder_yaw += motion_state.current_wheel2omega * dt;

    if (fabsf(motion_state.current_wheel2omega) > ENCODER_YAW_MIN_OMEGA) {
        // 指数加权：continuous_yaw = (1-w)*continuous_yaw + w*encoder_yaw
        float yaw_error = encoder_yaw - continuous_yaw;
        continuous_yaw += yaw_error * ENCODER_YAW_WEIGHT;
    }
#endif

    if (z_omega != NULL)
    {
        *z_omega = measured_omega_z;
    }

    // 返回角度制偏航角
    return -continuous_yaw * (180.0f / M_PI);
}