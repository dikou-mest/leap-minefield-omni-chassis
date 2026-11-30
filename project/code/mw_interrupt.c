#include "mw_interrupt.h"
#include "mw_queue.h"

uint8 once_count = 0;
static uint32 inter_count = 0;
volatile uint8 motion_running = 0; //  ISR 运行标志位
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
        if (DEBUG_FLAG && !PROTOCOL_UART_BINARY_EN)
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
        motion_state.current_omega = z_omega;

        if (DEBUG_FLAG && !PROTOCOL_UART_BINARY_EN)
            printf("z_angle_get:%.2f \r\n", motion_state.current_angle);


        if (DEBUG_FLAG && !PROTOCOL_UART_BINARY_EN)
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

        if (DEBUG_FLAG && !PROTOCOL_UART_BINARY_EN)
            printf("PIT_CH0_Callback\r\n");

        //==========================速度环15ms进行一次计算==========================//
        if (inter_count % 3 == 0)
        {
            float vx = 0, vy = 0;
            vx = pid_update(&overall_pid_x, motion_state.target_x, 0);
            vy = pid_update(&overall_pid_y, motion_state.target_y, 0); // motion_state.target_x/y已经过can通信获取到了
            kinematics_overall_speed_limit(vx, vy);
        }
        //==========================速度环15ms进行一次计算==========================//

        //==========================角度环和解算10ms进行一次计算==========================//
        if (inter_count % 2 == 0)
        {
            // 角度环误差计算与最短路径归一化 (-180° ~ +180°)
            float angle_err = motion_state.target_angle - motion_state.current_angle;
            while (angle_err > 180.0f)  angle_err -= 360.0f;
            while (angle_err < -180.0f) angle_err += 360.0f;

            // 死区处理（仅对误差应用死区，严禁篡改全局 current_angle 状态）
            if (fabsf(angle_err) < ANGLE_DEAD_ZONE)
            {
                angle_err = 0.0f;
            }

            // 角度环 PID 输出统一为角速度 (rad/s) 并硬限幅
            float target_omega_rad = pid_update(&angle_pid, angle_err, 0);
            #define MAX_ROTATION_RAD_S  4.0f
            if (target_omega_rad > MAX_ROTATION_RAD_S)  target_omega_rad = MAX_ROTATION_RAD_S;
            if (target_omega_rad < -MAX_ROTATION_RAD_S) target_omega_rad = -MAX_ROTATION_RAD_S;
            motion_state.target_omega = target_omega_rad;

            // 世界坐标系到车体坐标系的逆旋转投影变换（-θ 旋转）
            float rad = -motion_state.current_angle * (PI / 180.0f);
            float body_vx = (float)(motion_state.target_vx * cosf(rad) - motion_state.target_vy * sinf(rad));
            float body_vy = (float)(motion_state.target_vx * sinf(rad) + motion_state.target_vy * cosf(rad));

            double wheel_speeds[3] = { 0 };
            // 角速度逆解分量
            kinematics_inverse_complete(0, 0, motion_state.target_omega, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed);
            motion_state.wheel_angle2tar_l = (float)wheel_speeds[0];
            motion_state.wheel_angle2tar_r = (float)wheel_speeds[1];
            motion_state.wheel_angle2tar_b = (float)wheel_speeds[2];

            memset(&wheel_speeds, 0, sizeof(wheel_speeds));
            // 平移速度逆解分量（投影到车体坐标系后解算）
            kinematics_inverse_complete(body_vx, body_vy, 0, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed);
            motion_state.wheel_tar_l = (float)wheel_speeds[0];
            motion_state.wheel_tar_r = (float)wheel_speeds[1];
            motion_state.wheel_tar_b = (float)wheel_speeds[2];

            memset(&wheel_speeds, 0, sizeof(wheel_speeds));
        }
        //==========================角度环和解算10ms进行一次计算==========================//

        //==========================轮速环5ms进行一次计算==========================//
        // 1. 合成各单轮的物理闭环目标速度（平移分量 + 自转分量）
        float target_spd_l = motion_state.wheel_tar_l + motion_state.wheel_angle2tar_l;
        float target_spd_r = motion_state.wheel_tar_r + motion_state.wheel_angle2tar_r;
        float target_spd_b = motion_state.wheel_tar_b + motion_state.wheel_angle2tar_b;

        // 2. 轮速 PID 增量式闭环追踪合成后的总目标（激活 Kp 比例度，彻底消除自转内耗）
        motion_state.motor_duty_l += (int32)pid_update_incremental(&speed_pid_l, target_spd_l, motion_state.wheel_spd_l);
        motion_state.motor_duty_r += (int32)pid_update_incremental(&speed_pid_r, target_spd_r, motion_state.wheel_spd_r);
        motion_state.motor_duty_b += (int32)pid_update_incremental(&speed_pid_b, target_spd_b, motion_state.wheel_spd_b);

        // 2.1 增量累加值限幅(±10000)。驱动层只做局部限幅且不回写中间层状态，
        //     故必须在此处约束累加器，避免占空比饱和期间内部"虚账"无界增长，
        //     造成反向回退迟钝；限幅同时充当抗积分饱和。
        if (motion_state.motor_duty_l > 10000)       motion_state.motor_duty_l = 10000;
        else if (motion_state.motor_duty_l < -10000) motion_state.motor_duty_l = -10000;
        if (motion_state.motor_duty_r > 10000)       motion_state.motor_duty_r = 10000;
        else if (motion_state.motor_duty_r < -10000) motion_state.motor_duty_r = -10000;
        if (motion_state.motor_duty_b > 10000)       motion_state.motor_duty_b = 10000;
        else if (motion_state.motor_duty_b < -10000) motion_state.motor_duty_b = -10000;

        // 3. 总目标速度前馈（克服反电势，与 PID 协同）
        float ff_l = K_FEEDFORWARD * target_spd_l;
        float ff_r = K_FEEDFORWARD * target_spd_r;
        float ff_b = K_FEEDFORWARD * target_spd_b;

        // 4. 下发电机驱动并同步记录含前馈与限幅后的真实占空比 (供遥测准确上报)
        int32 raw_pwm_l = motion_state.motor_duty_l + (int32)ff_l;
        int32 raw_pwm_r = motion_state.motor_duty_r + (int32)ff_r;
        int32 raw_pwm_b = motion_state.motor_duty_b + (int32)ff_b;
        int32 pwm_l = func_limit(raw_pwm_l, 10000);
        int32 pwm_r = func_limit(raw_pwm_r, 10000);
        int32 pwm_b = func_limit(raw_pwm_b, 10000);
        motion_state.actual_pwm_l = pwm_l;
        motion_state.actual_pwm_r = pwm_r;
        motion_state.actual_pwm_b = pwm_b;

        hal_motor_set_duty_left(pwm_l);
        hal_motor_set_duty_right(pwm_r);
        hal_motor_set_duty_back(pwm_b);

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
    else
    {
        count_1ms = 0;
        queue_clear(&queue_x);
        queue_clear(&queue_y);
    }
}
