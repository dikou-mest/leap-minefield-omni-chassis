#include "app_system.h"

// 全局系统状态
system_status_t g_sys_status;
// 用于记录溢出次数
uint32_t tick_overflow_count = 0;
// 运动状态全局数据
motion_state_t motion_state = { 0 };
// 卡尔曼滤波参数
kalman_gyro_t kalman_z = { .last_angle = 0.02f };
// 三个pid环变量定义
pid_controller_t overall_pid = { 0 }; // 底盘pid
pid_controller_t angle_pid = { 0 };   // 角度环
pid_controller_t omega_pid = { 0 };   // 角度环
pid_controller_t speed_pid_l = { 0 }; // 左轮轮速环
pid_controller_t speed_pid_r = { 0 }; // 左轮轮速环
pid_controller_t speed_pid_b = { 0 }; // 左轮轮速环

// 按键状态
key_state_enum key1_last_state = KEY_RELEASE, key1_state = KEY_RELEASE, key2_last_state = KEY_RELEASE, key2_state = KEY_RELEASE, key3_last_state = KEY_RELEASE, key3_state = KEY_RELEASE, key4_last_state = KEY_RELEASE, key4_state = KEY_RELEASE, key5_last_state = KEY_RELEASE, key5_state = KEY_RELEASE, key6_last_state = KEY_RELEASE, key6_state = KEY_RELEASE;

// pid环变量定义
// pid环变量定义,以下为位置式pid
pid_value_t overall_pid_value = {
    .kp = 3.00,
    .ki = 0.00,
    .kd = 0.00 };
pid_value_t angle_pid_value = {
    .kp = -0.08,
    .ki = -0.00,
    .kd = -0.00 };

// 以下为增量式pid
pid_value_t speed_pid_l_value = {
    .kp = 1.00,
    .ki = 1.00,
    .kd = 0.00 };

pid_value_t speed_pid_r_value = {
    .kp = 1.00,
    .ki = 1.00,
    .kd = 0.00 };

pid_value_t speed_pid_b_value = {
    .kp = 1.00,
    .ki = 1.00,
    .kd = 0.00 };

/**
 * @brief 系统初始化
 */
 /**
  * @brief 系统初始化
  */
void system_init(void)
{
    // ===== 定时器初始化 =====
    timer_init(TC_TIME2_CH0, TIMER_US);
    timer_start(TC_TIME2_CH0);
    timer_clear(TC_TIME2_CH0);
    if (DEBUG_FLAG)
        printf("Timer init OK!\r\n");
    //  ===== 初始化系统状态 =====
    system_set_state(SYS_STATE_INIT);
    g_sys_status.tick = timer_get(TC_TIME2_CH0);
    if (DEBUG_FLAG)
        printf("timer:%d\r\n", g_sys_status.tick);
    // ===== 硬件初始化 =====
    hal_adc_init(); // ADC 初始化 (电压检测)
    if (DEBUG_FLAG)
        printf("ADC init OK!\r\n");
    hal_ble_init(); // BLE 模块初始化
    if (DEBUG_FLAG)
        printf("BLE init OK!\r\n");
    if (DISPLAY_FLAG)
    {
        hal_display_init(); // IPS200 显示屏初始化
        if (DEBUG_FLAG)
            printf("Display init OK!\r\n");
    }
    hal_encoder_init(); // 编码器初始化 (三轮速度反馈)
    if (DEBUG_FLAG)
        printf("Encoder init OK!\r\n");
    hal_gpio_init(5); // GPIO 初始化 (LED, 蜂鸣器, 按键等)
    if (DEBUG_FLAG)
        printf("GPIO init OK!\r\n");
    hal_motor_init(); // 电机 PWM 初始化
    if (DEBUG_FLAG)
        printf("Motor init OK!\r\n");
    hal_flash_init();
    if (DEBUG_FLAG)
        printf("flash init OK!\r\n");

    system_set_state(SYS_STATE_STOP);
    hal_read_flag_from_flash();
    if (g_sys_status.flash_read_flag)
        hal_read_data_from_flash();

    uint8 ret = hal_can_init(); // 重新初始化 CAN，确保通信正常
    if (DEBUG_FLAG && ret == 0)
        printf("CAN init OK!\r\n");
    // ===== 中间层初始化 =====
    mw_motion_init(); // 运动控制模块初始化 (包括 PID、运动学)
    motion_state.max_speed = 500;
    if (DEBUG_FLAG)
        printf("Motion init OK!\r\n");
    IMU_Init(); // IMU 初始化 (姿态估计)
    printf("IMU init OK!\r\n");
    IMU_Check(); // IMU 校准
    kalman_gyro_init(&kalman_z, 0.001f, 0.5f);
    if (DEBUG_FLAG)
        printf("Kalman init OK!\r\n");
    // ===== pit中断初始化 =====
    pit_ms_init(PIT_CH0, PIT_TIMER); // 5ms定时中断
    if (DEBUG_FLAG)
        printf("PIT init OK!\r\n");
    // ===== 启动画面 =====
    if (DISPLAY_FLAG)
    {
        tft180_clear();
        tft180_full(RGB565_RED);
        system_delay_ms(500);
        tft180_full(RGB565_GREEN);
        system_delay_ms(500);
        tft180_full(RGB565_YELLOW);
        system_delay_ms(500);

        // 显示初始化完成
        tft180_clear();
        tft180_show_string(0, 0, "System Ready");
    }
    // LED ,蜂鸣器表示启动完成
    if (BEE_FALG)
        hal_buzzer_set(0);
    hal_led_set(0, 0);
    hal_led_set(1, 0);
    hal_led_set(2, 0);
    system_delay_ms(500);
    hal_led_set(0, 1);
    hal_led_set(1, 1);
    hal_led_set(2, 1);
    system_delay_ms(500);
    hal_led_set(0, 0);
    hal_led_set(1, 0);
    hal_led_set(2, 0);
    system_delay_ms(500);
    hal_led_set(0, 1);
    hal_led_set(1, 1);
    hal_led_set(2, 1);
    system_delay_ms(500);
    hal_led_set(0, 0);
    hal_led_set(1, 0);
    hal_led_set(2, 0);
    if (BEE_FALG)
        hal_buzzer_set(1);
    if (DISPLAY_FLAG)
        tft180_clear();

}

/**
 * @brief 系统主循环更新
 */
void system_update(void)
{
    //==========================每次主循环所运行的代码==========================//

    // 局部变量定义区域
    // 局部变量定义区域

    if (DEBUG_FLAG)
    {
        printf("system_timer:%.3fs\r\n", g_sys_status.tick * 1.000 / (1000 * 1000));
        switch (system_get_state())
        {
        case SYS_STATE_INIT:
            printf("SYS_STATE_INIT\r\n");
            break;
        case SYS_STATE_RUNNING:
            printf("SYS_STATE_RUNNING\r\n");
            break;
        case SYS_STATE_STOP:
            printf("SYS_STATE_STOP\r\n");
            break;
        case SYS_STATE_ERROR:
            printf("SYS_STATE_ERROR\r\n");
            break;
        }
    }
    g_sys_status.tick = timer_get(TC_TIME2_CH0);

    // 电压检测
    g_sys_status.battery_voltag = hal_adc_read_voltage_raw();
    if (DEBUG_FLAG)
        printf("ADC Voltage Raw: %.2f\r\n", g_sys_status.battery_voltag);
    if (g_sys_status.battery_voltag < BATTERY_VOLTAG_MIN)
        system_set_state(SYS_STATE_ERROR);

    // // can通信,将值赋给motion_state.target_x等
    // uint8 ret = hal_can_receive_motion_cmd(); // 直接将can数据的运动数据赋值到motion_state中，实时刷新(具体实现见can接收中断回调函数)
    // if (ret)
    // {
    //     if (DEBUG_FLAG)
    //         printf("CAN Receive: %f ,%f\n", motion_state.target_x, motion_state.target_y);
    //     g_sys_status.can_receive_last_tick = g_sys_status.tick;
    //     motion_state.can_receive = 1;
    // }

    // 蓝牙通信,将值赋给motion_state.target_x等(调试专用)
    if (hal_ble_rx_interrupt_flag)
    {
        hal_ble_rx_interrupt_flag = 0;
        // hal_ble_rx_callback();
    }
    // 蓝牙通信,将值赋给motion_state.target_x等(调试专用)
    char text[64] = { 0 };
    sprintf(text, "Received data from BLE: target_x = %.2f, target_y = %.2f\r\n", motion_state.target_x, motion_state.target_y);
    hal_ble_send_string(text);

    // 按键检测(切换菜单相关按键)
    key2_state = key_get_state(KEY_2);
    if (key2_state == KEY_LONG_PRESS && key2_last_state != KEY_LONG_PRESS)
    {
        g_sys_status.screen_mode = (g_sys_status.screen_mode + 1) % 3;
        tft180_clear();
    }
    key2_last_state = key2_state;

    // spi屏幕显示
    key6_state = key_get_state(KEY_6);
    if (key6_state == KEY_LONG_PRESS && key6_last_state != KEY_LONG_PRESS)
    {
        g_sys_status.screen_show = !g_sys_status.screen_show;   // 调整spi屏幕
    }
    key6_last_state = key6_state;

    // 蜂鸣器(切换状态响1s，error状态持续响)
    if (BEE_FALG)
    {
        if (g_sys_status.tick - g_sys_status.buzzer_last_tick >= 1000 * 1000 && g_sys_status.state != SYS_STATE_ERROR)
            hal_buzzer_set(1);
        else
            hal_buzzer_set(0);
    }

    // // 超过1.5s未接收到can通信,减速处理
    // if (g_sys_status.tick - g_sys_status.can_receive_last_tick >= 1.5 * 1000 * 1000)
    // {
    //     motion_state.can_receive = 0;
    //     if (motion_state.target_y != 0 && motion_state.target_x != 0)
    //     {
    //         float k = motion_state.target_x / motion_state.target_y;
    //         if (motion_state.target_x >= 0)
    //             motion_state.target_x = 5 * k;
    //         else
    //             motion_state.target_x = -5 * k;
    //         if (motion_state.target_y >= 0)
    //             motion_state.target_y = 5;
    //         else
    //             motion_state.target_y = -5;
    //     }
    //     else if (motion_state.target_y != 0 && motion_state.target_x == 0)
    //     {
    //         if (motion_state.target_y >= 0)
    //             motion_state.target_y = 5;
    //         else
    //             motion_state.target_y = -5;
    //     }
    //     else if (motion_state.target_x != 0 && motion_state.target_y == 0)
    //     {
    //         if (motion_state.target_x >= 0)
    //             motion_state.target_x = 5;
    //         else
    //             motion_state.target_x = -5;
    //     }
    // }

    //==========================每次主循环所运行的代码==========================//

    //==========================状态更新==========================//
    switch (g_sys_status.state)
    {
    case SYS_STATE_STOP: // 初始化状态
    {
        for (uint8 i = 0; i < 3; i++)
            hal_led_set(i, 0);
        // ips200_show_string(10, 10, "System Stopped");
        key1_state = key_get_state(KEY_1);
        if (key1_state == KEY_LONG_PRESS && key1_last_state != KEY_LONG_PRESS)
        {
            system_set_state(SYS_STATE_RUNNING);
            kalman_gyro_init(&kalman_z, 0.001f, 0.5f); // z轴重新开始积分
        }
        key1_last_state = key1_state;
        mw_motion_emergency_stop();
        motion_running = 0; // 停止定时器中断回调函数的执行
        break;
    }
    case SYS_STATE_RUNNING:
    {
        for (uint8 i = 0; i < 3; i++)
            hal_led_set(i, 1);
        // ips200_show_string(10, 10, "System Running");
        key1_state = key_get_state(KEY_1);
        if (key1_state == KEY_LONG_PRESS && key1_last_state != KEY_LONG_PRESS)
        {
            system_set_state(SYS_STATE_STOP);
            motion_state.target_x = 0;
            motion_state.target_y = 0;
        }
        key1_last_state = key1_state;
        motion_running = 1; // 允许定时器中断回调函数的执行
        break;
    }
    case SYS_STATE_ERROR:
    {
        for (uint8 i = 0; i < 3; i++)
            hal_led_set(i, 1);
        // ips200_show_string(10, 10, "System Error!");
        mw_motion_emergency_stop();
        motion_running = 0; // 停止定时器中断回调函数的执行
        break;
    }
    default:
    {
        for (uint8 i = 0; i < 3; i++)
            hal_led_set(i, 0);
        mw_motion_emergency_stop();
        motion_running = 0; // 停止定时器中断回调函数的执行
        break;
    }
    }
    //==========================状态更新==========================//
    //==========================菜单更新==========================//
    if (!g_sys_status.screen_show)
    {
        switch (g_sys_status.screen_mode)
        {
        case SCREEN_MODE_HOME:
            hal_display_home_screen();
            break;
        case SCREEN_MODE_PARAMS:
            hal_display_params();
            break;
        case SCREEN_MODE_DEBUG:
            hal_display_sensor();
            break;
        }
    }

    //==========================菜单更新==========================//

    g_sys_status.last_tick = g_sys_status.tick; // 记录每次循环时间
}

/**
 *
 * @brief 系统状态转换
 */
void system_set_state(sys_state_t new_state)
{
    if (g_sys_status.state == new_state)
        return;

    if (DEBUG_FLAG)
        printf("System state transition: %d -> %d\r\n", g_sys_status.state, new_state);
    if (DISPLAY_FLAG)
    {
        char text[20] = { 0 };
        sprintf(text, "%d->%d", g_sys_status.state, new_state);
        if (!g_sys_status.screen_show)
            tft180_show_string(1, 0, text);
    }
    g_sys_status.buzzer_last_tick = g_sys_status.tick; // 记录状态改变时间

    g_sys_status.state = new_state;
}

/**
 * @brief 获取系统状态
 */
sys_state_t system_get_state(void)
{
    return g_sys_status.state;
}
