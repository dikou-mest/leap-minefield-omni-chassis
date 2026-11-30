/* 简单的 tft180 封装实现，调用库中的 tft180 接口 */

/*
1.主界面：显示电压，当前状态
2.参数调节界面：angle_pid_value，speed_pid_l_value，speed_pid_r_value，speed_pid_b_value
3.imu输出数据,encoder输出数据
4.保存当前参数至flash,清楚当前调节参数,imu660ra清楚z_angle积分累加

按键相关:key1,key2切换模式,key3长按切换到下一界面,key4长按切换到上一界面
*/

#include "hal_display.h"

static uint8 hal_display_should_refresh(void)
{
    static uint32 s_last_refresh_us = 0u;
    uint32 elapsed_us = (uint32)((g_sys_status.tick - s_last_refresh_us) & 0x1FFFFFFFUL);
    if (elapsed_us >= (uint32)DISPLAY_REFRESH_MS * 1000UL)
    {
        s_last_refresh_us = g_sys_status.tick;
        return 1u;
    }
    return 0u;
}

/**
 *
 * @brief 初始化tft180,SPI驱动,竖屏模式,6X8字体,白底黑字,完成后清屏
 *
 * @note 该函数无参数，也无返回值。
 */
void hal_display_init(void)
{
    tft180_set_dir(TFT180_CROSSWISE);
    tft180_init();
    tft180_set_font(TFT180_6X8_FONT);
    tft180_set_color(RGB565_BLACK, RGB565_WHITE);
    tft180_clear();
}

void hal_display_home_screen(void)
{
    char text[30] = { 0 };
    static uint8 write_flag = 0; // 用于控制是否写入flash
    key3_state = key_get_state(KEY_3);
    if (key3_state == KEY_LONG_PRESS && key3_last_state != KEY_LONG_PRESS)
        g_sys_status.flash_read_flag = !g_sys_status.flash_read_flag; // 切换是否从flash读取参数
    key4_state = key_get_state(KEY_4);
    if (key4_state == KEY_LONG_PRESS && key4_last_state != KEY_LONG_PRESS)
    {
        hal_write_data_to_flash(); // 将参数写入flash
        write_flag = 1;
    }
    if (hal_display_should_refresh())
    {
        sprintf(text, "HOME_SCREEN"); // 显示电池电压
        tft180_show_string(0, 0, text);
        sprintf(text, "Battery: %.2fV", g_sys_status.battery_voltag); // 显示电池电压
        tft180_show_string(0, 20, text);
        sprintf(text, "system_state: %d", g_sys_status.state); // 显示电池电压
        tft180_show_string(0, 40, text);
        sprintf(text, "rec_x:%.1f,rec_y:%.1f", motion_state.target_x / 10.0, motion_state.target_y / 10.0); // 显示can接收的目标坐标
        tft180_show_string(0, 60, text);
        sprintf(text, "while_time: %f", (g_sys_status.tick - g_sys_status.last_tick) * 1.000 / (1000 * 1000));
        tft180_show_string(0, 80, text);
        sprintf(text, "load_flash: %d", g_sys_status.flash_read_flag);
        tft180_show_string(0, 100, text);
        sprintf(text, "write_flash: %d", write_flag);
        tft180_show_string(0, 120, text);
    }
    key3_last_state = key3_state;
    key4_last_state = key4_state;
}

void hal_display_params(void)
{
    static uint32 params_num = 0; // 用于控制参数调节
    char text[30] = { 0 };
    if (hal_display_should_refresh())
    {
        sprintf(text, "PARAMS_SCREEN"); // 显示电池电压
        tft180_show_string(0, 0, text);
        sprintf(text, "ang:p%.2f i%.2f d%.2f", angle_pid_value.kp, angle_pid_value.ki, angle_pid_value.kd);
        // printf(text, "ang:p%.2f i%.2f d%.2f", angle_pid_value.kp, angle_pid_value.ki, angle_pid_value.kd);
        tft180_show_string(0, 20, text);
        sprintf(text, "lsd:p%.2f i%.2f d%.2f", speed_pid_l_value.kp, speed_pid_l_value.ki, speed_pid_l_value.kd);
        // printf(text, "lsd:p%.2f i%.2f d%.2f", speed_pid_l_value.kp, speed_pid_l_value.ki, speed_pid_l_value.kd);
        tft180_show_string(0, 40, text);
        sprintf(text, "rsd:p%.2f i%.2f d%.2f", speed_pid_r_value.kp, speed_pid_r_value.ki, speed_pid_r_value.kd);
        // printf(text, "rsd:p%.2f i%.2f d%.2f", speed_pid_r_value.kp, speed_pid_r_value.ki, speed_pid_r_value.kd);
        tft180_show_string(0, 60, text);
        sprintf(text, "bsd:p%.2f i%.2f d%.2f", speed_pid_b_value.kp, speed_pid_b_value.ki, speed_pid_b_value.kd);
        // printf(text, "bsd:p%.2f i%.2f d%.2f", speed_pid_b_value.kp, speed_pid_b_value.ki, speed_pid_b_value.kd);
        tft180_show_string(0, 80, text);
        sprintf(text, "max_speed:%.2f", motion_state.max_speed);
        // printf(text, "max_speed:%.2f", motion_state.max_speed);
        tft180_show_string(0, 100, text);
        sprintf(text, "params_num:%d", params_num);
        // printf(text, "params_num:%d", params_num);
        tft180_show_string(0, 120, text);
    }
    key3_state = key_get_state(KEY_3);
    if (key3_state == KEY_SHORT_PRESS)
        params_num = (params_num + 1) % 13;

    if (key3_state == KEY_LONG_PRESS && key3_last_state != KEY_LONG_PRESS)
    {
        switch (params_num)
        {
        case 0:
            angle_pid_value.kp += 0.02;
            angle_pid.kp = angle_pid_value.kp;
            break;
        case 1:
            angle_pid_value.ki += 0.02;
            angle_pid.ki = angle_pid_value.ki;

            break;
        case 2:
            angle_pid_value.kd += 0.02;
            angle_pid.kd = angle_pid_value.kd;

            break;
        case 3:
            speed_pid_l_value.kp += 0.02;
            speed_pid_l.kp = speed_pid_l_value.kp;

            break;
        case 4:
            speed_pid_l_value.ki += 0.02;
            speed_pid_l.ki = speed_pid_l_value.ki;

            break;
        case 5:
            speed_pid_l_value.kd += 0.02;
            speed_pid_l.kd = speed_pid_l_value.kd;

            break;
        case 6:
            speed_pid_r_value.kp += 0.02;
            speed_pid_r.kp = speed_pid_r_value.kp;

            break;
        case 7:
            speed_pid_r_value.ki += 0.02;
            speed_pid_r.ki = speed_pid_r_value.ki;

            break;
        case 8:
            speed_pid_r_value.kd += 0.02;
            speed_pid_r.kd = speed_pid_r_value.kd;

            break;
        case 9:
            speed_pid_b_value.kp += 0.02;
            speed_pid_b.kp = speed_pid_b_value.kp;

            break;
        case 10:
            speed_pid_b_value.ki += 0.02;
            speed_pid_b.ki = speed_pid_b_value.ki;

            break;
        case 11:
            speed_pid_b_value.kd += 0.02;
            speed_pid_b.kd = speed_pid_b_value.kd;

            break;
        case 12:
            motion_state.max_speed += 20;
            break;
        }
    }
    key4_state = key_get_state(KEY_4);
    if (key4_state == KEY_LONG_PRESS && key4_last_state != KEY_LONG_PRESS)
    {
        switch (params_num)
        {
        case 0:
            angle_pid_value.kp -= 0.02;
            angle_pid.kp = angle_pid_value.kp;
            break;
        case 1:
            angle_pid_value.ki -= 0.02;
            angle_pid.ki = angle_pid_value.ki;
            break;
        case 2:
            angle_pid_value.kd -= 0.02;
            angle_pid.kd = angle_pid_value.kd;
            break;
        case 3:
            speed_pid_l_value.kp -= 0.02;
            speed_pid_l.kp = speed_pid_l_value.kp;
            break;
        case 4:
            speed_pid_l_value.ki -= 0.02;
            speed_pid_l.ki = speed_pid_l_value.ki;
            break;
        case 5:
            speed_pid_l_value.kd -= 0.02;
            speed_pid_l.kd = speed_pid_l_value.kd;
            break;
        case 6:
            speed_pid_r_value.kp -= 0.02;
            speed_pid_r.kp = speed_pid_r_value.kp;
            break;
        case 7:
            speed_pid_r_value.ki -= 0.02;
            speed_pid_r.ki = speed_pid_r_value.ki;
            break;
        case 8:
            speed_pid_r_value.kd -= 0.02;
            speed_pid_r.kd = speed_pid_r_value.kd;
            break;
        case 9:
            speed_pid_b_value.kp -= 0.02;
            speed_pid_b.kp = speed_pid_b_value.kp;
            break;
        case 10:
            speed_pid_b_value.ki -= 0.02;
            speed_pid_b.ki = speed_pid_b_value.ki;
            break;
        case 11:
            speed_pid_b_value.kd -= 0.02;
            speed_pid_b.kd = speed_pid_b_value.kd;
            break;
        case 12:
            motion_state.max_speed -= 20;
            break;
        }
    }
    key3_last_state = key3_state;
    key4_last_state = key4_state;

}

void hal_display_sensor(void)
{
    if (!hal_display_should_refresh())
    {
        return;
    }
    char text[30] = { 0 };
    sprintf(text, "SENSOR_SCREEN"); // 显示电池电压
    tft180_show_string(0, 0, text);
    sprintf(text, "z_angle:%.2f", motion_state.current_angle);
    tft180_show_string(0, 20, text);
    sprintf(text, "l_spd:%.2f", motion_state.wheel_spd_l);
    tft180_show_string(0, 40, text);
    sprintf(text, "r_spd:%.2f", motion_state.wheel_spd_r);
    tft180_show_string(0, 60, text);
    sprintf(text, "b_spd:%.2f", motion_state.wheel_spd_b);
    tft180_show_string(0, 80, text);
}

//  其余功能见zf_device_tft180中显示函数
