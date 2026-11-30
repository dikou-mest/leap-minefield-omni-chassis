// filepath: mw_motion.c
// 应用层运动控制模块实现

#include "mw_motion.h"

// ================================ PID 控制器 ================================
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
    pid_init(&overall_pid, overall_pid_value.kp, overall_pid_value.ki, overall_pid_value.kd, FLT_MAX, -FLT_MAX);
    pid_init(&overall_pid_x, overall_pid_value.kp, overall_pid_value.ki, overall_pid_value.kd, FLT_MAX, -FLT_MAX);
    pid_init(&overall_pid_y, overall_pid_value.kp, overall_pid_value.ki, overall_pid_value.kd, FLT_MAX, -FLT_MAX);
    pid_init(&angle_pid, angle_pid_value.kp, angle_pid_value.ki, angle_pid_value.kd, +5000, -5000);

    pid_init(&speed_pid_l, speed_pid_l_value.kp, speed_pid_l_value.ki, speed_pid_l_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN); // 位置式pid(此处限幅即填充参数，无实际意义)
    pid_init(&speed_pid_r, speed_pid_r_value.kp, speed_pid_r_value.ki, speed_pid_r_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);
    pid_init(&speed_pid_b, speed_pid_b_value.kp, speed_pid_b_value.ki, speed_pid_b_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);

    pid_init(&angle2speed_pid_l, angle2speed_pid_l_value.kp, angle2speed_pid_l_value.ki, angle2speed_pid_l_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);
    pid_init(&angle2speed_pid_r, angle2speed_pid_r_value.kp, angle2speed_pid_r_value.ki, angle2speed_pid_r_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);
    pid_init(&angle2speed_pid_b, angle2speed_pid_b_value.kp, angle2speed_pid_b_value.ki, angle2speed_pid_b_value.kd, PID_OUTPUT_MAX, PID_OUTPUT_MIN);
    // 初始化低通滤波器 (截止频率参数，建议 0.1-0.3)
    filter_wheel_l.alpha = FILTER_ALPHA;
    filter_wheel_r.alpha = FILTER_ALPHA;
    filter_wheel_b.alpha = FILTER_ALPHA;
    filter_wheel_l.prev_value = 0.0f;
    filter_wheel_r.prev_value = 0.0f;
    filter_wheel_b.prev_value = 0.0f;
}

// ================================ 更新轮子速度＋累加路程 ================================
void mw_motion_update_wheel_speed(void)
{
    // 从编码器读取转数，计算轮子线速度
    // 假设轮子半径为 R mm，单圈编码器计数为 N_PPR
    // 线速度 = (转数 * 2π * R) / T

    // 获取编码器计数
    int count_l = hal_encoder_get_count_left();
    int count_r = hal_encoder_get_count_right();
    int count_b = hal_encoder_get_count_back();

    // 这里计算速度的单位是相对速度 (mm/s等效)
    float speed_l = (float)(count_l * 2 * PI * WHEEL_R * 1000.0000 / (4 * 1024 * 1 * PIT_TIMER));
    float speed_r = (float)(count_r * 2 * PI * WHEEL_R * 1000.0000 / (4 * 1024 * 1 * PIT_TIMER));  // 右轮转速取反
    float speed_b = (float)(count_b * 2 * PI * WHEEL_R * 1000.0000 / (4 * 1024 * 1 * PIT_TIMER));

    // 累计距离，用于惯导实现 ，计算底盘在世界坐标系下的速度分量(x,y轴速度)并累加路程
    // 1. 通过轮速环计算出当前底盘的速度分量(vx, vy)以及用于互补滤波的角速度(current_wheel2omega)
    double temp_vx, temp_vy, temp_omega;
    kinematics_forward_triangle_optimized((double[]) { speed_l, speed_r, speed_b }, WHEEL_L,
        (double*)&temp_vx, (double*)&temp_vy, (double*)&temp_omega);
    motion_state.current_vx = (float)temp_vx;
    motion_state.current_vy = (float)temp_vy;
    motion_state.current_wheel2omega = (float)temp_omega;
    // 2. 将底盘速度分量旋转到世界坐标系下，并累加到总路程中(角度使用的是融合后的陀螺仪角度进行积分以及卡尔曼滤波)
    // printf(" current_angle:%.2f", motion_state.current_angle);
    kinematics_odometry_update(motion_state.current_vx, motion_state.current_vy, motion_state.current_angle, PIT_TIMER / 1000.0f);



    // // 【关键修复】如果单片机/编码器只能读出正数绝对值速度(无方向感知)，
    // // 我们必须依靠电机下发的 PWM 符号来强制赋予它真实的方向，否则会导致深度倒转的正反馈死锁！
    // if (motion_state.motor_duty_l < 0 && speed_l > 0) speed_l = -speed_l;
    // if (motion_state.motor_duty_r < 0 && speed_r > 0) speed_r = -speed_r;
    // if (motion_state.motor_duty_b < 0 && speed_b > 0) speed_b = -speed_b;

    // 应用低通滤波去除噪声
    motion_state.wheel_spd_l = low_pass_filter(&filter_wheel_l, speed_l);
    motion_state.wheel_spd_r = low_pass_filter(&filter_wheel_r, speed_r);
    motion_state.wheel_spd_b = low_pass_filter(&filter_wheel_b, speed_b);

    // printf("vx:%.0f vy:%.0f angle:%.2f\n",
    //     motion_state.current_vx, motion_state.current_vy, motion_state.current_angle);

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

    // 重置目标速度与实际 PWM 累加/输出状态 (保护遥测上报一致性)
    motion_state.target_vx = 0.0f;
    motion_state.target_vy = 0.0f;
    motion_state.target_omega = 0.0f;
    motion_state.wheel_tar_l = 0.0;
    motion_state.wheel_tar_r = 0.0;
    motion_state.wheel_tar_b = 0.0;
    motion_state.wheel_angle2tar_l = 0.0;
    motion_state.wheel_angle2tar_r = 0.0;
    motion_state.wheel_angle2tar_b = 0.0;
    motion_state.motor_duty_l = 0;
    motion_state.motor_duty_r = 0;
    motion_state.motor_duty_b = 0;
    motion_state.actual_pwm_l = 0;
    motion_state.actual_pwm_r = 0;
    motion_state.actual_pwm_b = 0;

    // 重置实际运行的 PID 控制器状态 (避免停机/急停前误差残留在恢复后引发突跳)
    pid_reset(&speed_pid_l);
    pid_reset(&speed_pid_r);
    pid_reset(&speed_pid_b);
    pid_reset(&angle_pid);
    pid_reset(&overall_pid_x);
    pid_reset(&overall_pid_y);

    // hal_ble_send_string("Emergency stop!\n");
}

void mw_motion_inertial_navigation(void)
{
    static uint8 enter_index = 0;

    // ==================== 首次进入：找最近航点 ====================
    if (!g_sys_status.init_ready)
    {
        enter_index = 0;

        float best_dist2 = 100000000.0f;
        for (uint8 i = 0; i < POINT_NUM; i++)
        {
            float dx = point_x[i] - motion_state.distance_x;
            float dy = point_y[i] - motion_state.distance_y;
            float d2 = dx * dx + dy * dy;
            if (d2 < best_dist2)
            {
                best_dist2 = d2;
                enter_index = i;
            }
        }
        g_sys_status.init_ready = true;
    }

    // ==================== 当前目标航点 ====================
    float target_x = point_x[enter_index];
    float target_y = point_y[enter_index];

    // ==================== 位置误差 ====================
    float error_x = target_x - motion_state.distance_x;
    float error_y = target_y - motion_state.distance_y;
    float dist_to_wp = sqrtf(error_x * error_x + error_y * error_y);

    // ==================== 到达判断 ====================
    if (dist_to_wp < 200.0f)  // 200mm 阈值
    {
        enter_index = (enter_index + 1) % POINT_NUM;  // 循环遍历
    }

    // ==================== 输出到 PID 链 ====================
    motion_state.target_x = error_x;
    motion_state.target_y = error_y;
    // printf("index:%d,target:%.1f ,%.1f,error:%.1f ,%.1f\r\n", enter_index, target_x, target_y, error_x, error_y);
}
