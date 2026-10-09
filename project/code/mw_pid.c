// filepath: middle_pid.c
// 中层 PID 速度控制器实现

#include "mw_pid.h"
#include <math.h>

// ================================ PID 初始化 ================================
void pid_init(pid_controller_t* pid, float kp, float ki, float kd, float output_max, float output_min)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->target = 0.0f;
    pid->current = 0.0f;

    pid->error = 0.0f;
    pid->error_prev = 0.0f;
    pid->error_prev_prev = 0.0f;
    pid->error_sum = 0.0f;

    pid->output = 0.0f;
    pid->output_max = output_max;
    pid->output_min = output_min;
}

// ================================ PID 更新计算 ================================
float pid_update(pid_controller_t* pid, float target, float current)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->target = target;
    pid->current = current;
    // 计算误差
    pid->error = pid->target - pid->current;
    // P (比例) 项
    float p_out = pid->kp * pid->error;
    // I (积分) 项 - 累积误差
    pid->error_sum += pid->error;

    // 防止积分饱和 (抗积分饱和)
    float i_limit = 20.0f; // 只有角度环用到了ki，使用主要作用对象是角度环(其实就是懒得再在结构体里面加一个i_limit参数了)
    if (pid->error_sum > i_limit)
    {
        pid->error_sum = i_limit;
    }
    else if (pid->error_sum < -i_limit)
    {
        pid->error_sum = -i_limit;
    }

    float i_out = pid->ki * pid->error_sum;

    // D (微分) 项 - 误差变化率
    float error_rate = pid->error - pid->error_prev;
    float d_out = pid->kd * error_rate;

    pid->error_prev = pid->error;

    // 计算总输出
    pid->output = p_out + i_out + d_out;

    // 输出限幅
    if (pid->output > pid->output_max)
    {
        pid->output = pid->output_max;
    }
    else if (pid->output < pid->output_min)
    {
        pid->output = pid->output_min;
    }

    return pid->output;
}

float pid_update_incremental(pid_controller_t* pid, float target, float current)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->target = target;
    pid->current = current;

    // 计算误差
    pid->error = pid->target - pid->current;

    // P (比例) 项
    float p_out = pid->kp * (pid->error - pid->error_prev);

    // I (积分) 项 - 累积误差
    float i_out = pid->ki * pid->error;

    // D (微分) 项 - 误差变化率
    float error_rate = pid->error - 2 * pid->error_prev + pid->error_prev_prev;
    float d_out = pid->kd * error_rate;

    // 赋值误差
    pid->error_prev_prev = pid->error_prev;
    pid->error_prev = pid->error;

    // 计算总输出
    pid->output = p_out + i_out + d_out;

    // 输出限幅
    if (pid->output > pid->output_max)
    {
        pid->output = pid->output_max;
    }
    else if (pid->output < pid->output_min)
    {
        pid->output = pid->output_min;
    }

    return pid->output;
}

// ================================ 获取 PID 输出 ================================
float pid_get_output(pid_controller_t* pid)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    return pid->output;
}

// ================================ 重置 PID ================================
void pid_reset(pid_controller_t* pid)
{
    // 语言: 中文
    if (pid == NULL)
    {
        return;
    }

    pid->error = 0.0f;
    pid->error_prev = 0.0f;
    pid->error_prev_prev = 0.0f;
    pid->error_sum = 0.0f;
    pid->output = 0.0f;
}

// ================================ 设置 PID 参数 ================================
void pid_set_params(pid_controller_t* pid, float kp, float ki, float kd)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}
