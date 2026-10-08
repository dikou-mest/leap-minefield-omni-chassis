// filepath: hal_motor.c
// 电机分量逻辑层实现 - PWM 驱动三个轮子

#include "hal_motor.h"

// ================================ 电机初始化 ================================
void hal_motor_init(void)
{
    // 初始化三个轮子的 PWM 通道，频率 20kHz，初始占空比 0

    pwm_init(MOTOR_L_PWM_CH, 20000, 0);
    pwm_init(MOTOR_R_PWM_CH, 20000, 0);
    pwm_init(MOTOR_B_PWM_CH, 20000, 0);

    gpio_init(LIN_1, GPO, 1, GPO_PUSH_PULL);
    gpio_init(LIN_2, GPO, 0, GPO_PUSH_PULL); // 正向

    gpio_init(RIN_1, GPO, 1, GPO_PUSH_PULL);
    gpio_init(RIN_2, GPO, 0, GPO_PUSH_PULL); // 正向

    gpio_init(BIN_1, GPO, 1, GPO_PUSH_PULL);
    gpio_init(BIN_2, GPO, 0, GPO_PUSH_PULL); // 正向
}

// ================================ PWM 符号处理 ================================
static void _set_pwm_signed(pwm_channel_enum ch, int32 duty)
{
    // // 死区补偿：超过阈值后在输出上叠加死区值，使电机响应线性化
    // if (duty < ZONE_VELOCITY)
    //     duty += (int32)ZONE_VELOCITY; // 补偿死区，确保小输出也能驱动力矩

    if (duty > 10000)
        duty = 10000;
    pwm_set_duty(ch, (uint32)duty);
}

// ================================ 单轮速度控制 ================================
void hal_motor_set_duty_left(int32 duty)
{
    uint8 flag = 0;
    // 设置左轮 PWM 占空比
    if (duty < 0)
    {
        // 反向
        gpio_set_level(LIN_1, 0);
        gpio_set_level(LIN_2, 1);
        duty = -duty; // 转为正数处理占空比
        flag = 1;
    }
    else
    {
        // 正向
        gpio_set_level(LIN_1, 1);
        gpio_set_level(LIN_2, 0);
        flag = 0;
    }
    if (duty >= 10000)
    {
        duty = 10000;
        if (flag)
            motion_state.motor_duty_l = -10000;
        else
            motion_state.motor_duty_l = 10000;
    }

    _set_pwm_signed(MOTOR_L_PWM_CH, duty);
}

void hal_motor_set_duty_right(int32 duty)
{
    uint8 flag = 0; // 正向0,反向1

    // 设置右轮 PWM 占空比
    if (duty < 0)
    {
        // 反向
        gpio_set_level(RIN_1, 0);
        gpio_set_level(RIN_2, 1);
        duty = -duty; // 转为正数处理占空比
        flag = 1;
    }
    else
    {
        // 正向
        gpio_set_level(RIN_1, 1);
        gpio_set_level(RIN_2, 0);
        flag = 0;
    }
    if (duty >= 10000)
    {
        duty = 10000;
        if (flag)
            motion_state.motor_duty_r = -10000;
        else
            motion_state.motor_duty_r = 10000;
    }
    _set_pwm_signed(MOTOR_R_PWM_CH, duty);
}

void hal_motor_set_duty_back(int32 duty)
{
    uint8 flag = 0; // 正向0,反向1
    // 设置后轮 PWM 占空比
    if (duty < 0)
    {
        // 反向
        gpio_set_level(BIN_1, 0);
        gpio_set_level(BIN_2, 1);
        duty = -duty; // 转为正数处理占空比
        flag = 1;
    }
    else
    {
        // 正向
        gpio_set_level(BIN_1, 1);
        gpio_set_level(BIN_2, 0);
        flag = 0;
    }
    if (duty >= 10000)
    {
        duty = 10000;
        if (flag)
            motion_state.motor_duty_b = -10000;
        else
            motion_state.motor_duty_b = 10000;
    }
    _set_pwm_signed(MOTOR_B_PWM_CH, duty);
}

// ================================ 批量设置三轮速度 ================================
void hal_motor_set_duty_all(int32 duty_left, int32 duty_right, int32 duty_back)
{
    // 同时设置三个轮子的 PWM 占空比
    hal_motor_set_duty_left(duty_left);
    hal_motor_set_duty_right(duty_right);
    hal_motor_set_duty_back(duty_back);
}

// ================================ 停止所有电机 ================================
void hal_motor_stop_all(void)
{
    // 停止所有轮子的转动
    hal_motor_set_duty_all(0, 0, 0);
}
