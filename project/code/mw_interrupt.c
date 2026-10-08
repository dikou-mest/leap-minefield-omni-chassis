#include "mw_interrupt.h"
#include "mw_queue.h"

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


        // =================================霍尔传感器更新＋惯导累加路程＋编码器角速度估算(轮线速度更新到motion_state.wheel_spd_l,motion_state.wheel_spd_r,motion_state.wheel_spd_b,current_vx,currnet_vy) =================================//
        mw_motion_update_wheel_speed();

        //============================================= 对角度数据进行处理 =============================================//
        // 1. imu660ra 角度更新(更新到motion_state.current_angle,current_omega用不到)
        imu660ra_get_acc();
        imu660ra_get_gyro();
        // 2. 去精度防零漂
        imu660ra_gyro_z = (int16)((imu660ra_gyro_z / 10) * 10); // 去精度防零漂

        // 方法2：使用积分以及ZUPT修正得到当前角度
        sensor_imu_t imu_value = (sensor_imu_t){
            .accel_x = imu660ra_acc_x,
            .accel_y = imu660ra_acc_y,
            .accel_z = imu660ra_acc_z,
            .gyro_x = imu660ra_gyro_x,
            .gyro_y = imu660ra_gyro_y,
            .gyro_z = imu660ra_gyro_z,
        };
        float z_omega = 0;
        motion_state.current_angle = attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.000);

        if (DEBUG_FLAG)
            printf("z_angle_get:%.2f \r\n", motion_state.current_angle);


        if (DEBUG_FLAG)
            printf("wheel_spd_l: %f,wheel_spd_r: %f,wheel_spd_b: %f\r\n", motion_state.wheel_spd_l, motion_state.wheel_spd_r, motion_state.wheel_spd_b);
        //========================================================原始数据获取========================================================//

        //========================================================进行pid计算========================================================//
        if (!motion_running)
        {
            return; //  禁用定时器
        }

        if (motion_state.can_receive == 0)
        {
            mw_motion_inertial_navigation(); // 在can未接收到数据，进行惯导跑圈进行处理
        }

        if (DEBUG_FLAG)
            printf("PIT_CH0_Callback\r\n");

        //==========================速度环15ms进行一次计算==========================//
        if (inter_count % 3 == 0)
        {
            float vx = 0, vy = 0;
            vx = pid_update(&overall_pid, motion_state.target_x, 0);
            vy = pid_update(&overall_pid, motion_state.target_y, 0); // motion_state.target_x/y已经过can通信获取到了
            kinematics_overall_speed_limit(vx, vy);
        }
        //==========================速度环15ms进行一次计算==========================//

        //==========================角度环和解算10ms进行一次计算==========================//
        if (inter_count % 2 == 0)
        {
            if (fabsf(motion_state.current_angle) < ANGLE_DEAD_ZONE)
            {
                motion_state.current_angle = 0.0f;
            }
            float angle_output = pid_update(&angle_pid, 0, motion_state.current_angle); // 由于角度逆时针为正(陀螺仪位置在背面),轮子顺时针为正,故需要取反

            motion_state.target_omega = angle_output; // 传入运动解算
            printf("target_omega:%.2f\r\n", motion_state.target_omega);
            double wheel_speeds[3] = { 0 };
            // printf("%.2f,%.2f,%.2f\r\n", motion_state.target_vx, motion_state.target_vy, motion_state.target_omega);
            // printf("%.2f ,0.00\r\n", motion_state.current_angle);
            // char text[20] = {0};
            // sprintf(text, "%.2f ,0.00\r\n", motion_state.current_angle);
            // hal_ble_send_string(text);
            kinematics_inverse_complete(0, 0, motion_state.target_omega, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 轮速环无需死区(后轮相反方向为y轴，顺时针90°为x轴)
            motion_state.wheel_angle2tar_l = wheel_speeds[0];
            motion_state.wheel_angle2tar_r = wheel_speeds[1];
            motion_state.wheel_angle2tar_b = wheel_speeds[2];
            printf("%.2f,%.2f,%.2f\r\n", wheel_speeds[0], wheel_speeds[1], wheel_speeds[2]);

            memset(&wheel_speeds, 0, sizeof(wheel_speeds));
            kinematics_inverse_complete(motion_state.target_vx, motion_state.target_vy, 0, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 轮速环无需死区(后轮相反方向为y轴，顺时针90°为x轴)
            motion_state.wheel_tar_l = wheel_speeds[0];
            motion_state.wheel_tar_r = wheel_speeds[1];
            motion_state.wheel_tar_b = wheel_speeds[2];
            printf("%.2f,%.2f,%.2f\r\n", wheel_speeds[0], wheel_speeds[1], wheel_speeds[2]);

            memset(&wheel_speeds, 0, sizeof(wheel_speeds));

        }
        //==========================角度环和解算10ms进行一次计算==========================//

        //==========================轮速环5ms进行一次计算==========================//
        float ff_l = K_FEEDFORWARD * motion_state.wheel_tar_l;
        float ff_r = K_FEEDFORWARD * motion_state.wheel_tar_r;
        float ff_b = K_FEEDFORWARD * motion_state.wheel_tar_b;

        motion_state.motor_duty_l += (int32)pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
        motion_state.motor_duty_r += (int32)pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
        motion_state.motor_duty_b += (int32)pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);

        float angle_l = K_FEEDFORWARD * motion_state.wheel_angle2tar_l;
        float angle_r = K_FEEDFORWARD * motion_state.wheel_angle2tar_r;
        float angle_b = K_FEEDFORWARD * motion_state.wheel_angle2tar_b;

        hal_motor_set_duty_left((int32)(motion_state.motor_duty_l + ff_l + angle_l));
        hal_motor_set_duty_right((int32)(motion_state.motor_duty_r + ff_r + angle_r));
        hal_motor_set_duty_back((int32)(motion_state.motor_duty_b + ff_b + angle_b));

        if (DEBUG_FLAG)
        {
            // printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
            // char text[64];
            // printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
            // hal_ble_send_string(text);
        }
        //==========================轮速环5ms进行一次计算==========================//
        //========================================================进行pid计算========================================================//
        inter_count = (inter_count + 1) % 6;
    }
}


void PIT_CH18_Callback(void) // 1ms
{
    static uint64_t count_1ms = 0;
    if (motion_state.can_receive == 1)
    {
        count_1ms++;
        queue_write(&queue_x, motion_state.temp_x);
        queue_write(&queue_y, motion_state.temp_y);
        if (count_1ms >= CAN_RESOPND_DELAY_MS)
        {
            motion_state.target_x = queue_read(&queue_x);
            motion_state.target_y = queue_read(&queue_y);
        }
    }
}
