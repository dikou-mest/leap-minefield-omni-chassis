#include "debug.h"

void key_test(void);
void buzzer_test(void);
void adc_test(void);
void bluetooth_test(void);
void encoder_test(void);
void motor_test(void);
void back_rate_pid_test(void);
void left_rate_pid_test(void);
void right_rate_pid_test(void);
void imu660_test(void);
void kinematics_test(void);
void angle_pid_test(void);
void overall_pid_test(void);
void can_receive_test(void);
void display_test(void);
void flash_test(void);
void distance_test(void);



void cyt4bb7_test(test_type type)
{
    switch (type)
    {
    case TEST_UART:
        printf("hello_world\r\n"); // 串口打印测试
        break;
    case TEST_KEY:
        key_test(); // 按键功能测试
        break;
    case TEST_BUZZER:
        buzzer_test(); // 蜂鸣器发声测试
        break;
    case TEST_ADC:
        adc_test(); // ADC电压采样测试
        break;
    case TEST_BLE:
        bluetooth_test(); // 蓝牙无线通信测试
        break;
    case TEST_ENCODER:
        encoder_test(); // 编码器测速与计数值测试
        break;
    case TEST_MOTOR:
        motor_test(); // 电机驱动转向与PWM测试
        break;
    case B_TEST_RATE_PID:
        back_rate_pid_test(); // 后轮速度环PID闭环测试
        break;
    case R_TEST_RATE_PID:
        right_rate_pid_test(); // 右轮速度环PID闭环测试
        break;
    case L_TEST_RATE_PID:
        left_rate_pid_test(); // 左轮速度环PID闭环测试
        break;
    case TEST_IMU:
        imu660_test(); // IMU660RA 姿态与陀螺仪测试
        break;
    case TEST_KINEMATICS:
        kinematics_test(); // 底盘三轮逆运动学解算测试
        break;
    case TEST_ANGLE_PID:
        angle_pid_test(); // 偏航角闭环PID控制测试
        break;
    case TEST_OVERALL_PID:
        overall_pid_test(); // 整车全局位置/速度PID闭环测试
        break;
    case TEST_CAN:
        can_receive_test(); // CAN通信接收指令测试
        break;
    case TEST_DISPLAY:
        display_test(); // TFT180屏幕显示测试
        break;
    case TEST_FLASH:
        flash_test(); // Flash参数存储与读取恢复测试
        break;
    case TEST_DISTANCE:
        distance_test(); // 里程计推算累计位移测试
        break;
    default:
        printf("Invalid test type\r\n");
    }
}

void key_test(void)
{
    static uint8 init_flag = 0;
    static uint8 key_state[6] = { 0 };
    if (!init_flag)
        hal_gpio_init(5);
    key_scanner();
    key_state[0] = key_get_state(KEY_1);
    key_state[1] = key_get_state(KEY_2);
    key_state[2] = key_get_state(KEY_3);
    key_state[3] = key_get_state(KEY_4);
    key_state[4] = key_get_state(KEY_5);
    key_state[5] = key_get_state(KEY_6);
    if (key_state[0] != KEY_RELEASE || key_state[1] != KEY_RELEASE || key_state[2] != KEY_RELEASE || key_state[3] != KEY_RELEASE || key_state[4] != KEY_RELEASE || key_state[5] != KEY_RELEASE)
        printf("KEY1: %d, KEY2: %d, KEY3: %d, KEY4: %d, KEY5: %d, KEY6: %d\r\n", key_state[0], key_state[1], key_state[2], key_state[3], key_state[4], key_state[5]);
    init_flag = 1;
    system_delay_ms(10);
}

void buzzer_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
        hal_gpio_init(5);
    hal_buzzer_set(0);
    system_delay_ms(500);
    hal_buzzer_set(1);
    system_delay_ms(500);
    init_flag = 1;
}

void adc_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
        hal_adc_init();
    float adc_value = hal_adc_read_voltage_raw();
    printf("ADC Voltage Raw: %.2f\r\n", adc_value);
    system_delay_ms(500);
    init_flag = 1;
}

void bluetooth_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
        hal_ble_init();
    // if (hal_ble_send_string("BLE TEST!"))
        // printf("success\r\n")'
        // else
        // printf("false\r\n");
    if (hal_ble_rx_interrupt_flag)
    {
        hal_ble_rx_interrupt_flag = 0;
        // hal_ble_rx_callback();
        char text[64] = { 0 };
        sprintf(text, "Received data from BLE: target_x = %.2f, target_y = %.2f\r\n", motion_state.target_x, motion_state.target_y);
        hal_ble_send_string(text);
    }
    init_flag = 1;
    system_delay_ms(500);
}

// 轮系编码器顺序：左轮、后轮、右轮
void encoder_test(void) // 编码器采集与线速度/角速度解算测试
{

    static uint8 init_flag = 0;
    static float angle_l = 0, angle_r = 0, angle_b = 0;
    static float speed_l = 0, speed_r = 0, speed_b = 0;
    float omega_l = 0, omega_r = 0, omega_b = 0;
    if (!init_flag)
        hal_encoder_init();
    // mw_motion_update_wheel_speed();
    // printf("speed_b : %.2f\r\n", motion_state.wheel_spd_b);

    int encoder_l = hal_encoder_get_count_left();                                          // 获取左轮编码器原始计数值
    int encoder_b = hal_encoder_get_count_back();                                          // 获取后轮编码器原始计数值
    int encoder_r = hal_encoder_get_count_right();                                         // 获取右轮编码器原始计数值

    speed_l = (float)(encoder_l * 2 * PI * WHEEL_R * 1000 / (4 * 1024 * 1 * PIT_TIMER)); // 左轮线速度 mm/s
    omega_l = encoder_l * 360.0000 / (4 * 1024 * 1 * PIT_TIMER);                             // 左轮角速度 = 计数值 * 360 / (编码器线数 * 4倍频 * 减速比 * PIT_TIMER) (deg/ms)
    angle_l += omega_l * PIT_TIMER;

    speed_r = (float)(encoder_r * 2 * PI * WHEEL_R * 1000 / (4 * 1024 * 1 * PIT_TIMER)); // 右轮线速度 mm/s
    omega_r = encoder_r * 360.0000 / (4 * 1024 * 1 * PIT_TIMER);                             // 右轮角速度 = 计数值 * 360 / (编码器线数 * 4倍频 * 减速比 * PIT_TIMER) (deg/ms)
    angle_r += omega_r * PIT_TIMER;

    speed_b = (float)(encoder_b * 2 * PI * WHEEL_R * 1000 / (4 * 1024 * 1 * PIT_TIMER)); // 后轮线速度 mm/s
    omega_b = encoder_b * 360.0000 / (4 * 1024 * 1 * PIT_TIMER);                             // 后轮角速度 = 计数值 * 360 / (编码器线数 * 4倍频 * 减速比 * PIT_TIMER) (deg/ms)
    angle_b += omega_b * PIT_TIMER;



    printf("l:angle : %f ,speed = %f ,dis = %f\r\n", angle_l, speed_l, angle_l * WHEEL_R);
    printf("r:angle : %f ,speed = %f ,dis = %f\r\n", angle_r, speed_r, angle_r * WHEEL_R);
    printf("b:angle : %f ,speed = %f ,dis = %f\r\n\r\n\r\n", angle_b, speed_b, angle_b * WHEEL_R);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

// 电机测试：左轮、后轮、右轮依次转动
void motor_test(void)
{
    static uint8 init_flag = 0;
    static int temp = 2000;
    if (!init_flag)
        hal_motor_init();
    hal_motor_set_duty_left(2000);
    system_delay_ms(500);
    hal_motor_set_duty_left(0);
    hal_motor_set_duty_back(2000);
    system_delay_ms(500);
    hal_motor_set_duty_back(0);
    hal_motor_set_duty_right(2000);
    system_delay_ms(500);
    hal_motor_set_duty_right(0);
    system_delay_ms(2000);

    printf("duty : %d\r\n", temp);
    // temp -= 2000;
    system_delay_ms(500);
    init_flag = 1;
}

// 后轮单轮增量式速度闭环 PID 测试
void back_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_b = 1000;
    }
    mw_motion_update_wheel_speed();
    float ff_b = K_FEEDFORWARD * motion_state.wheel_tar_b;

    motion_state.motor_duty_b += pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);
    hal_motor_set_duty_back((int32)(ff_b + motion_state.motor_duty_b));

    printf("%.2f,%.2f,%.2f\r\n", motion_state.wheel_spd_b, motion_state.wheel_tar_b, (float)(motion_state.motor_duty_b + ff_b));
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

// 左轮单轮增量式速度闭环 PID 测试
void left_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_l = 700.00; // 设定目标速度 700mm/s
    }
    // 轮速更新与增量式 PID 计算
    // 计算前馈并输出电机 PWM
    mw_motion_update_wheel_speed();
    float ff_l = K_FEEDFORWARD * motion_state.wheel_tar_l;

    // // 大偏差分段前馈控制（调试备用）
    // if (fabs(motion_state.wheel_spd_l - motion_state.wheel_tar_l) > fabs(motion_state.wheel_tar_l * 0.50f))
    // {
    //     hal_motor_set_duty_left((int32)(ff_l));
    // }
    // else
    // {
    motion_state.motor_duty_l += pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
    hal_motor_set_duty_left((int32)(ff_l + motion_state.motor_duty_l));
    // }


    // char text[20];
    // sprintf(text, "%.2f\r\n", motion_state.wheel_spd_b);
    // hal_ble_send_string(text);
    printf("%.2f,%.2f,%.2f\r\n", motion_state.wheel_spd_l, motion_state.wheel_tar_l, (float)motion_state.motor_duty_l + ff_l);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

// 右轮单轮增量式速度闭环 PID 测试
void right_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_r = 1000;
    }
    mw_motion_update_wheel_speed();
    float ff_r = K_FEEDFORWARD * motion_state.wheel_tar_r;

    motion_state.motor_duty_r += pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
    hal_motor_set_duty_right((int32)(ff_r + motion_state.motor_duty_r));

    printf("%.2f,%.2f,%.2f\r\n", motion_state.wheel_spd_r, motion_state.wheel_tar_r, (float)(motion_state.motor_duty_r + ff_r));
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

/* ---------- IMU660RA 姿态与零偏校准测试 ---------- */
void imu660_test(void)
{
    sensor_imu_t imu_value;
    static uint8 init_flag = 0;
    float z_omega = 0;

    if (!init_flag)
    {
        // 1. 初始化 IMU
        while (IMU_Init() < 0)
        {
            printf("IMU init failed\r\n");
            if (IMU_Init() == 0)
                break;
        }

        // 2. 检查 IMU 连通性
        IMU_Check();

        // 3. 清零轮速状态
        motion_state.wheel_spd_l = 0;
        motion_state.wheel_spd_r = 0;
        motion_state.wheel_spd_b = 0;
        motion_state.current_wheel2omega = 0.0f;

        // 4. 等待传感器上电稳定
        system_delay_ms(1000);

        // 5. 循环采样200次预跑收敛姿态解算
        for (int i = 0; i < 200; i++)
        {
            imu660ra_get_acc();
            imu660ra_get_gyro();

            // 构造 IMU 传感器数据结构体
            imu_value = (sensor_imu_t){
                .accel_x = imu660ra_acc_x,
                .accel_y = imu660ra_acc_y,
                .accel_z = imu660ra_acc_z,
                .gyro_x = imu660ra_gyro_x,
                .gyro_y = imu660ra_gyro_y,
                .gyro_z = imu660ra_gyro_z,
            };
            attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.0f);
            system_delay_ms(PIT_TIMER);
        }

        // 6. 重置偏航角，设当前朝向为 0 度初始基准
        IMU_ReInit();

        init_flag = 1;
    }

    // 7. 正常周期采样
    imu660ra_get_acc();
    imu660ra_get_gyro();

    // 填充传感器数据
    imu_value = (sensor_imu_t){
        .accel_x = imu660ra_acc_x,
        .accel_y = imu660ra_acc_y,
        .accel_z = imu660ra_acc_z,
        .gyro_x = imu660ra_gyro_x,
        .gyro_y = imu660ra_gyro_y,
        .gyro_z = imu660ra_gyro_z,
    };

    // 四元数融合解算得到当前偏航角 z_angle (deg)
    float z_angle = attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.0f);
    printf("%.2f\r\n", z_angle);
    system_delay_ms(PIT_TIMER);
}

// 全向底盘速度边界约束验证:
// Vy = +- motion_state.max_speed
// (sqrt(3)/2) * Vx + 1/2 Vy = +- motion_state.max_speed
// (sqrt(3)/2) * Vy + 1/2 Vx = +- motion_state.max_speed
// 验证逆运动学分配给三轮的速度是否在限速范围之内
void kinematics_test(void)
{
    double vx = 500, vy = 0, omega = 0, wheel_velocity[3] = { 0 };
    kinematics_inverse_complete(vx, vy, omega, WHEEL_L, WHEEL_R, wheel_velocity, motion_state.max_speed);
    for (uint8 i = 0; i < 3; i++)
    {
        printf("%.2f ", wheel_velocity[i]);
    }
    printf("\r\n");
    system_delay_ms(500);
}

void angle_pid_test(void)
{
    static uint8 init_flag = 0;
    sensor_imu_t imu_value;
    float z_omega = 0;
    float z_angle = 0;
    static int num = 0;
    static float angle_output = 0;
    static uint8 wheel_moving = false; // 轮子是否已经转动
    static float error_output = 0.00f;
    if (!init_flag)
    {
        // ========== 同 imu660_test：初始化 IMU ==========
        while (IMU_Init() < 0)
        {
            printf("IMU init failed\r\n");
            if (IMU_Init() == 0)
                break;
        }
        IMU_Check();

        // 清轮速（防止残留值影响 ZUPT 零速更新的 encoder 静止判断）
        motion_state.wheel_spd_l = 0;
        motion_state.wheel_spd_r = 0;
        motion_state.wheel_spd_b = 0;
        motion_state.current_wheel2omega = 0.0f;

        system_delay_ms(1000);

        // ========== 同 imu660_test：200 次预跑收敛 ==========
        for (int i = 0; i < 200; i++)
        {
            imu660ra_get_acc();
            imu660ra_get_gyro();
            imu_value = (sensor_imu_t){
                .accel_x = imu660ra_acc_x,
                .accel_y = imu660ra_acc_y,
                .accel_z = imu660ra_acc_z,
                .gyro_x = imu660ra_gyro_x,
                .gyro_y = imu660ra_gyro_y,
                .gyro_z = imu660ra_gyro_z,
            };
            attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.0f);
            system_delay_ms(PIT_TIMER);
        }

        // ========== 同 imu660_test：设当前朝向为 0° ==========
        IMU_ReInit();

        // ========== 原 angle_pid_test 的其余硬件与中间件初始化 ==========
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        hal_ble_init();
        motion_state.max_speed = WHEEL_MAX_SPEED;

        init_flag = 1;
    }

    // ========== 同 imu660_test：读取 IMU 并获取当前航向角 ==========
    imu660ra_get_acc();
    imu660ra_get_gyro();
    imu_value = (sensor_imu_t){
        .accel_x = imu660ra_acc_x,
        .accel_y = imu660ra_acc_y,
        .accel_z = imu660ra_acc_z,
        .gyro_x = imu660ra_gyro_x,
        .gyro_y = imu660ra_gyro_y,
        .gyro_z = imu660ra_gyro_z,
    };
    z_angle = attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.0f);

    // ========== 角度环与轮速环串级控制逻辑 ==========
    if (num)
    {
        if (fabsf(z_angle) < ANGLE_DEAD_ZONE)
        {
            z_angle = 0.0f;
        }
        // else
        // {
        //     error_output = ANGLE_DEAD_ZONE_OUTPUT * z_angle;
        // }

        motion_state.current_angle = z_angle;
        angle_output = pid_update(&angle_pid, 0, motion_state.current_angle);
        if (fabsf(motion_state.current_angle) < 3.0f)
        {
            if (angle_output > 0.0f)
                angle_output += 20.0f;
            else
                angle_output -= 20.0f;
        }
        motion_state.target_omega = angle_output;
    }

    double wheel_speeds[3] = { 0 };
    kinematics_inverse_complete(0, 0, motion_state.target_omega, WHEEL_L, WHEEL_R,
        wheel_speeds, (double)motion_state.max_speed);
    motion_state.wheel_tar_l = wheel_speeds[0];
    motion_state.wheel_tar_r = wheel_speeds[1];
    motion_state.wheel_tar_b = wheel_speeds[2];

    // 轮速内环控制
    mw_motion_update_wheel_speed();

    motion_state.motor_duty_l += (int32)pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
    motion_state.motor_duty_r += (int32)pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
    motion_state.motor_duty_b += (int32)pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);

    float ff_l = K_FEEDFORWARD * motion_state.wheel_tar_l;
    float ff_r = K_FEEDFORWARD * motion_state.wheel_tar_r;
    float ff_b = K_FEEDFORWARD * motion_state.wheel_tar_b;

    hal_motor_set_duty_left((int32)(ff_l));
    hal_motor_set_duty_right((int32)(ff_r));
    hal_motor_set_duty_back((int32)(ff_b));
    // ===================================================


    printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d\n",
        motion_state.current_angle,
        angle_output,
        motion_state.wheel_tar_l,
        motion_state.wheel_tar_r,
        motion_state.wheel_tar_b,
        motion_state.wheel_spd_l,
        motion_state.wheel_spd_r,
        motion_state.wheel_spd_b,
        motion_state.motor_duty_l,
        motion_state.motor_duty_r,
        motion_state.motor_duty_b);

    system_delay_ms(PIT_TIMER);
    num = (num + 1) % 2;
}

// 整车全局位置/速度 PID 测试 (target_x, target_y 经位置环产生目标 vx, vy 送入逆解)
void overall_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        motion_state.target_x = 0;   // 模拟目标位置 X (mm)
        motion_state.target_y = 500; // 模拟目标位置 Y (mm)
    }
    motion_state.target_vx = pid_update(&overall_pid_x, motion_state.target_x, 0);
    motion_state.target_vy = pid_update(&overall_pid_y, motion_state.target_y, 0);
    // 位置环 PID 调节目标速度 vx, vy，并限制各单轮最大合成线速度不超过 max_speed，保证加减速平稳

    double wheel_speeds[3] = { 0 };
    kinematics_inverse_complete(motion_state.target_vx, motion_state.target_vy, 0, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 三轮逆解计算目标轮速
    motion_state.wheel_tar_l = wheel_speeds[0];
    motion_state.wheel_tar_r = wheel_speeds[1];
    motion_state.wheel_tar_b = wheel_speeds[2];

    // 轮速内环跟踪
    mw_motion_update_wheel_speed();
    motion_state.motor_duty_l += pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
    motion_state.motor_duty_r += pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
    motion_state.motor_duty_b += pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);

    hal_motor_set_duty_left(motion_state.motor_duty_l);
    hal_motor_set_duty_right(motion_state.motor_duty_r);
    hal_motor_set_duty_back(motion_state.motor_duty_b);

    printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
    char text[64] = { 0 };
    snprintf(text, sizeof(text), "%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
    hal_ble_send_string(text);

    init_flag = 1;
    system_delay_ms(PIT_TIMER);
}



void can_receive_test(void)
{
    static uint8 init_flag = 0;

    if (init_flag == 0)
    {
        uint32 can_clk = Check_CLK_HF2();
        printf("CAN Clock: %lu Hz\n", can_clk);

        while (hal_can_init() < 0)
            printf("CAN init failed\n");
    }
    uint8 ret = hal_can_receive_motion_cmd();
    if (ret)
    {
        printf("CAN Receive: %f ,%f\n", motion_state.temp_x, motion_state.temp_y);
    }
    system_delay_ms(5);
    init_flag = 1;
}

void display_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        hal_display_init();
        system_delay_ms(100); // 延时等待屏幕初始化稳定
    }
    tft180_show_string(0, 0, "Hello World!");
    system_delay_ms(100000);
    init_flag = 1;
}

void flash_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        hal_flash_init();
        system_delay_ms(100); // 延时等待 Flash 初始化稳定
    }
    // 测试参数写入: 验证掉电重读是否能正确恢复参数，避免读取到全 0xFF 或未初始化脏数据
    angle_pid_value.kp = 0.00;
    angle_pid_value.ki = 0.00;
    angle_pid_value.kd = 0.00;
    speed_pid_l_value.kp = 0.00;
    speed_pid_l_value.ki = 0.00;
    speed_pid_l_value.kd = 0.00;
    speed_pid_r_value.kp = 0.00;
    speed_pid_r_value.ki = 0.00;
    speed_pid_r_value.kd = 0.00;
    speed_pid_b_value.kp = 0.05;
    speed_pid_b_value.ki = 0.05;
    speed_pid_b_value.kd = 0.05;
    motion_state.max_speed = 20;
    uint8 ret = hal_write_data_to_flash();
    if (ret)
        printf("flash write success\r\n");

    // 从 Flash 重新读取并打印校验
    hal_read_data_from_flash();
    printf("flash read angle:kp:%.2f,ki:%.2f,kd:%.2f\r\n", angle_pid_value.kp, angle_pid_value.ki, angle_pid_value.kd);
    printf("flash read spdl:kp:%.2f,ki:%.2f,kd:%.2f\r\n", speed_pid_l_value.kp, speed_pid_l_value.ki, speed_pid_l_value.kd);
    printf("flash read spdr:kp:%.2f,ki:%.2f,kd:%.2f\r\n", speed_pid_r_value.kp, speed_pid_r_value.ki, speed_pid_r_value.kd);
    printf("flash read spdb:kp:%.2f,ki:%.2f,kd:%.2f\r\n", speed_pid_b_value.kp, speed_pid_b_value.ki, speed_pid_b_value.kd);
    printf("flash read maxspd:%.2f\r\n", motion_state.max_speed);
    system_delay_ms(2000);
}


void distance_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        hal_encoder_init();
    }
    mw_motion_update_wheel_speed();
    printf("distance_x:%.2f ,distance_y:%.2f\r\n", motion_state.distance_x, motion_state.distance_y);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}
