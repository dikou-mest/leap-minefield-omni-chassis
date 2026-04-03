#include "mw_interrupt.h"

uint8 once_count = 0;
static uint32 inter_count = 0;
uint8 motion_running = 0; //  ISR 运行标志位
void PIT_CH0_Callback(void)
{
    if (!once_count)
    {
        hal_encoder_clear_all(); // 启动时清零编码器计数，确保初始状态正确
        once_count = 1;
    }
    else
    {
        //========================================================原始数据获取========================================================//
        // 按键扫描放在中断(确保能响应按键)
        uint8 key_state1 = 0, key_state2 = 0, key_state3 = 0;
        key_scanner();
        key_state1 = key_get_state(KEY_1);
        key_state2 = key_get_state(KEY_2);
        key_state3 = key_get_state(KEY_3);
        if (DEBUG_FLAG)
            printf("key1:%d,key2:%d,key3:%d\r\n", key_state1, key_state2, key_state3);

        // imu660ra 角度更新(更新到motion_state.current_angle,current_omega用不到)
        imu660ra_get_acc();
        imu660ra_get_gyro();
        // 卡尔曼滤波
        imu660ra_gyro_z = (int16)((imu660ra_gyro_z / 10) * 10);
        float filtered_angle = kalman_gyro_filter(&kalman_z, imu660ra_gyro_transition(imu660ra_gyro_z), PIT_TIMER / 1000.000f); // z轴开始积分
        motion_state.current_angle = filtered_angle;                                                                            // 角度赋值
        if (DEBUG_FLAG)
            printf("z_angle_get:%.2f \r\n", motion_state.current_angle);

        // 霍尔传感器更新(轮线速度更新到motion_state.wheel_spd_l,motion_state.wheel_spd_r,motion_state.wheel_spd_b)
        mw_motion_update_wheel_speed();
        if (DEBUG_FLAG)
            printf("wheel_spd_l: %f,wheel_spd_r: %f,wheel_spd_b: %f\r\n", motion_state.wheel_spd_l, motion_state.wheel_spd_r, motion_state.wheel_spd_b);
        //========================================================原始数据获取========================================================//

        //========================================================进行pid计算========================================================//
        if (!motion_running)
            return; //  禁用定时器

        if (DEBUG_FLAG)
            printf("PIT_CH0_Callback\r\n");

        //==========================速度环15ms进行一次计算==========================//
        if (inter_count % 3 == 0)
        {
            // if (motion_state.target_x >= 10)
            //     motion_state.target_vx =  motion_state.max_speed - 150;
            // else
            //     motion_state.target_vx =  motion_state.max_speed -  motion_state.max_speed * motion_state.target_x / 10;
            motion_state.target_vx = pid_update(&overall_pid, motion_state.target_x, 0);
            // if (motion_state.target_y >= 10)
            //     motion_state.target_vy =  motion_state.max_speed - 150;
            // else
            //     motion_state.target_vy =  motion_state.max_speed -  motion_state.max_speed * motion_state.target_y / 10;

            motion_state.target_vy = pid_update(&overall_pid, motion_state.target_y, 0); // motion_state.target_x/y已经过can通信获取到了
        }
        //==========================速度环15ms进行一次计算==========================//

        //==========================角度环和解算10ms进行一次计算==========================//
        if (inter_count % 2 == 0)
        {
            float angle_output = pid_update(&angle_pid, 0, motion_state.current_angle); // 由于角度逆时针为正(陀螺仪位置在背面),轮子顺时针为正,故需要取反

            motion_state.target_omega = angle_output; // 传入运动解算
            double wheel_speeds[3] = {0};
            // printf("%.2f,%.2f,%.2f\r\n", motion_state.target_vx, motion_state.target_vy, motion_state.target_omega);
            // printf("%.2f ,0.00\r\n", motion_state.current_angle);
            // char text[20] = {0};
            // sprintf(text, "%.2f ,0.00\r\n", motion_state.current_angle);
            // hal_ble_send_string(text);
            kinematics_inverse_complete(motion_state.target_vx, motion_state.target_vy, motion_state.target_omega, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 轮速环无需死区(后轮相反方向为y轴，顺时针90°为x轴)
            motion_state.wheel_tar_l = wheel_speeds[0];
            motion_state.wheel_tar_r = wheel_speeds[1];
            motion_state.wheel_tar_b = wheel_speeds[2];
            // printf("%.2f,%.2f,%.2f\r\n", wheel_speeds[0], wheel_speeds[1], wheel_speeds[2]);
        }
        //==========================角度环和解算10ms进行一次计算==========================//

        //==========================轮速环5ms进行一次计算==========================//

        motion_state.motor_duty_l += pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
        motion_state.motor_duty_r += pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
        motion_state.motor_duty_b += pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);

        hal_motor_set_duty_left(motion_state.motor_duty_l);
        hal_motor_set_duty_right(motion_state.motor_duty_r);
        hal_motor_set_duty_back(motion_state.motor_duty_b);

        if (DEBUG_FLAG)
        {
            printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
            char text[64];
            printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
            // hal_ble_send_string(text);
        }
        //==========================轮速环5ms进行一次计算==========================//
        //========================================================进行pid计算========================================================//
        inter_count = (inter_count + 1) % 6;
    }
}
