// filepath: mw_motion.c
// 应用层运动控制模块实现

#include "mw_motion.h"

// ================================ PID 控制器 ================================
static pid_controller_t pid_left;  // 左轮 PID
static pid_controller_t pid_right; // 右轮 PID
static pid_controller_t pid_back;  // 后轮 PID

static low_pass_filter_t filter_wheel_l, filter_wheel_r, filter_wheel_b;

// 低通滤波函数
static float low_pass_filter(low_pass_filter_t* filter, float current_value)
{
    if (filter == NULL)
        return current_value;
    filter->prev_value = filter->alpha * current_value + (1.0f - filter->alpha) * filter->prev_value;
    return filter->prev_value;
}

// ================================ 初始化 ================================
void mw_motion_init(void)
{
    // 初始化 PID 控制器
    pid_init(&overall_pid, overall_pid_value.kp, overall_pid_value.ki, overall_pid_value.kd, 10000, -10000);
    pid_init(&angle_pid, angle_pid_value.kp, angle_pid_value.ki, angle_pid_value.kd, +5000, -5000);

    pid_init(&speed_pid_l, speed_pid_l_value.kp, speed_pid_l_value.ki, speed_pid_l_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN); // 增量式pid(此处限幅即填充参数，无实际意义)
    pid_init(&speed_pid_r, speed_pid_r_value.kp, speed_pid_r_value.ki, speed_pid_r_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);
    pid_init(&speed_pid_b, speed_pid_b_value.kp, speed_pid_b_value.ki, speed_pid_b_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);

    // 初始化低通滤波器 (截止频率参数，建议 0.1-0.3)
    filter_wheel_l.alpha = FILTER_ALPHA;
    filter_wheel_r.alpha = FILTER_ALPHA;
    filter_wheel_b.alpha = FILTER_ALPHA;
    filter_wheel_l.prev_value = 0.0f;
    filter_wheel_r.prev_value = 0.0f;
    filter_wheel_b.prev_value = 0.0f;
}

// ================================ 更新轮子速度 ================================
void mw_motion_update_wheel_speed(void)
{
    // 从编码器读取转数，计算轮子线速度
    // 假设轮子半径为 R mm，单圈编码器计数为 N_PPR
    // 线速度 = (转数 * 2π * R) / T

    // 获取编码器计数
    int count_l = hal_encoder_get_count_left();
    int count_r = hal_encoder_get_count_right();
    int count_b = hal_encoder_get_count_back();

    // 简化处理: 假设编码器计数 == 轮子转动的"单位"
    // 实际需要根据编码器分辨率和轮子直径计算真实速度
    // 这里计算速度的单位是相对速度 (mm/s等效)

    float speed_l = (float)(count_l * 2 * PI * WHEEL_R * 1000.0000 / (46.8 * 10.57 * PIT_TIMER));
    float speed_r = (float)(count_r * 2 * PI * WHEEL_R * 1000.0000 / (46.8 * 10.57 * PIT_TIMER));
    float speed_b = (float)(count_b * 2 * PI * WHEEL_R * 1000.0000 / (46.8 * 10.57 * PIT_TIMER));

    // 应用低通滤波去除噪声
    motion_state.wheel_spd_l = low_pass_filter(&filter_wheel_l, speed_l);
    motion_state.wheel_spd_r = low_pass_filter(&filter_wheel_r, speed_r);
    motion_state.wheel_spd_b = low_pass_filter(&filter_wheel_b, speed_b);
}

// ================================ 设置速度指令 ================================
void mw_motion_set_velocity(float vx, float vy, float omega)
{
    motion_state.target_vx = vx;
    motion_state.target_vy = vy;
    motion_state.target_omega = omega;
}

// ================================ 紧急停止 ================================
void mw_motion_emergency_stop(void)
{
    // 立即停止所有电机
    hal_motor_stop_all();

    // 重置目标速度
    motion_state.target_vx = 0.0f;
    motion_state.target_vy = 0.0f;
    motion_state.target_omega = 0.0f;

    // 重置 PID 控制器
    pid_reset(&pid_left);
    pid_reset(&pid_right);
    pid_reset(&pid_back);

    // hal_ble_send_string("Emergency stop!\n");
}
