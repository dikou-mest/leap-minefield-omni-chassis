#include "debug.h"

void led_test(void);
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
void kalman_gyro_test(void);
void can_receive_test(void);
void display_test(void);
void flash_test(void);

void cyt4bb7_test(test_type type)
{
    switch (type)
    {
    case TEST_UART:
        printf("hello_world\r\n"); // 串口测试
        break;
    case TEST_LED:
        led_test(); // LED测试
        break;
    case TEST_KEY:
        key_test(); // 按键测试
        break;
    case TEST_BUZZER:
        buzzer_test(); // 蜂鸣器测试
        break;
    case TEST_ADC:
        adc_test(); // ADC测试
        break;
    case TEST_BLE:
        bluetooth_test(); // 蓝牙测试
        break;
    case TEST_ENCODER:
        encoder_test(); // 编码器测试
        break;
    case TEST_MOTOR:
        motor_test(); // 电机测试
        break;
    case B_TEST_RATE_PID:
        back_rate_pid_test(); // 速度PID测试
        break;
    case R_TEST_RATE_PID:
        right_rate_pid_test();
        break;
    case L_TEST_RATE_PID:
        left_rate_pid_test();
        break;
    case TEST_IMU:
        imu660_test();
        break;
    case TEST_KINEMATICS:
        kinematics_test();
        break;
    case TEST_ANGLE_PID:
        angle_pid_test();
        break;
    case TEST_OVERALL_PID:
        overall_pid_test();
        break;
    case TEST_KALMAN_GYRO:
        kalman_gyro_test();
        break;
    case TEST_CAN:
        can_receive_test();
        break;
    case TEST_DISPLAY:
        display_test();
        break;
    case TEST_FLASH:
        flash_test();
        break;
    default:
        printf("Invalid test type\r\n");
    }
}

void led_test(void)
{
    static uint8 pin = 1, init_flag = 0;
    if (!init_flag)
        hal_gpio_init(5);
    hal_led_set(0, pin);
    system_delay_ms(500);
    hal_led_set(1, pin);
    system_delay_ms(500);
    hal_led_set(2, pin);
    system_delay_ms(500);
    pin = !pin;
    init_flag = 1;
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

void encoder_test(void) // 用于测试后轮
{

    static uint8 init_flag = 0;
    static float angle = 0;
    static float speed = 0;
    float omega = 0;
    if (!init_flag)
        hal_encoder_init();
    // mw_motion_update_wheel_speed();
    // printf("speed_b : %.2f\r\n", motion_state.wheel_spd_b);

    int encoder_l = hal_encoder_get_count_left();                                          // 获取编码器的脉冲数
    omega = encoder_l * 360.0000 / (46.8 * 10.57 * PIT_TIMER);                              // 角速度 = 脉冲数 * 360 / (减速比 * 分辨率 * 分频数 * PIT_TIMER)(o/ms)
    speed = (float)(encoder_l * 2 * PI * WHEEL_R * 1000 / (46.8 * 10.57 * 1 * PIT_TIMER)); // 线速度mm/s
    angle += omega * PIT_TIMER;
    printf("angle : %f ,omega: %f ,speed = %f\r\n", angle, omega, speed);
    char test[64] = { 0 };
    sprintf(test, "speed = %f\r\n", speed);
    ble6a20_send_string(test);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

void motor_test(void)
{
    static uint8 init_flag = 0;
    static int temp = -1000;
    if (!init_flag)
        hal_motor_init();
    hal_motor_set_duty_left(10000);
    // hal_motor_set_duty_back(7000);
    // hal_motor_set_duty_right(7000);
    printf("duty : %d\r\n", temp);
    // temp -= 2000;
    // system_delay_ms(500);
    init_flag = 1;
}

// 轮子转动以顺时针转动为正方向
void back_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_b = -400; // 最大500mm/s
    }
    // 计算轮速 PID 输出wheel_spd_l
    // 将计算得到的 PWM 占空比输出到电机
    mw_motion_update_wheel_speed();
    float pid_out = pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);
    motion_state.motor_duty_b += pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);
    hal_motor_set_duty_back(motion_state.motor_duty_b); // 增量式积分限幅位于改函数内部
    // char text[20];
    // sprintf(text, "%.2f\r\n", motion_state.wheel_spd_b);
    // hal_ble_send_string(text);
    printf("%.2f,%.2f,%.2f\r\n", motion_state.wheel_spd_b, motion_state.wheel_tar_b, (float)motion_state.motor_duty_b);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}
void left_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_l = -300.00; // 最大500mm/s
    }
    // 计算轮速 PID 输出wheel_spd_l
    // 将计算得到的 PWM 占空比输出到电机
    mw_motion_update_wheel_speed();
    motion_state.motor_duty_l += pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
    hal_motor_set_duty_left(motion_state.motor_duty_l);
    // char text[20];
    // sprintf(text, "%.2f\r\n", motion_state.wheel_spd_b);
    // hal_ble_send_string(text);
    printf("%.2f,%.2f,%.2f\r\n", motion_state.wheel_spd_l, motion_state.wheel_tar_l, (float)motion_state.motor_duty_l);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}
void right_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_r = -400; // 最大500mm/s
    }
    // 计算轮速 PID 输出wheel_spd_l
    // 将计算得到的 PWM 占空比输出到电机
    mw_motion_update_wheel_speed();
    motion_state.motor_duty_r += pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
    hal_motor_set_duty_right(motion_state.motor_duty_r);
    // char text[20];
    // sprintf(text, "%.2f\r\n", motion_state.wheel_spd_b);
    // hal_ble_send_string(text);
    printf("%.2f,%.2f,%.2f\r\n", motion_state.wheel_spd_r, motion_state.wheel_tar_r, (float)motion_state.motor_duty_r);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

void imu660_test(void)
{
    sensor_imu_t imu_value;
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        while (IMU_Init() < 0)
        {
            printf("IMU init failed\r\n");
            if (IMU_Init() == 0)
                break;
        }
        IMU_Check();
    }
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
    float z_omega = 0;
    float z_angle = attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.000);
    printf("%.2f\r\n", z_angle);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}

// 整体速度约束条件:
// Vy = +- motion_state.max_speed
// (根号3)/2 * Vx + 1/2Vy= +- motion_state.max_speed
// (根号3)/2 * Vy + 1/2Vx= +- motion_state.max_speed
// 也必须预留部分多余速度,使得其可以约束角度
// 因此 Vx ,Vy传入前应该依照改约束条件进行处理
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
    float angle_output = 0;

    // 该部分为测得z轴角度值
    sensor_imu_t imu_value;
    if (!init_flag)
    {
        while (IMU_Init() < 0)
            printf("IMU init failed\r\n");
        IMU_Check();
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        hal_ble_init();
        kalman_gyro_init(&kalman_z, 0.001f, 0.5f);
    }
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
    float z_omega = 0;
    float z_angle = attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER * 2 / 1000.000);

    // 卡尔曼滤波
    imu660ra_gyro_z = (int16)((imu660ra_gyro_z / 10) * 10);
    float filtered_angle = kalman_gyro_filter(&kalman_z, imu660ra_gyro_transition(imu660ra_gyro_z), PIT_TIMER * 2 / 1000.0f);
    // 该部分为测得z轴角度值
    motion_state.current_angle = filtered_angle;                          // 角度
    angle_output = pid_update(&angle_pid, 0, motion_state.current_angle); // 由于角度逆时针为正(陀螺仪位置在背面),轮子顺时针为正,故需要取反
    // printf("%.2f,%.2f\r\n", motion_state.current_angle, angle_output);

    motion_state.target_omega = angle_output; // 传入运动解算
    double wheel_speeds[3] = { 0 };
    kinematics_inverse_complete(500, 500, motion_state.target_omega, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 轮速环无需死区(后轮相反方向为y轴，顺时针90°为x轴)
    motion_state.wheel_tar_l = wheel_speeds[0];
    motion_state.wheel_tar_r = wheel_speeds[1];
    motion_state.wheel_tar_b = wheel_speeds[2];

    // 轮速环
    mw_motion_update_wheel_speed();
    motion_state.motor_duty_l += pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
    motion_state.motor_duty_r += pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
    motion_state.motor_duty_b += pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);

    hal_motor_set_duty_left(motion_state.motor_duty_l);
    hal_motor_set_duty_right(motion_state.motor_duty_r);
    hal_motor_set_duty_back(motion_state.motor_duty_b);

    printf("%.2f,0.00\r\n", motion_state.current_angle);
    char text[64];
    sprintf(text, "%.2f,0.00,%.2f\r\n", motion_state.current_angle, angle_pid.kp);
    hal_ble_send_string(text);

    // // 以下为角速度环(暂时不给)
    // angle_output = 0.00f; // 暂定给目标角速度
    // motion_state.current_omega = z_omega;
    // motion_state.target_omega = pid_update(&omega_pid, angle_output, motion_state.current_omega);
    // printf("%.2f,%.2f\r\n", z_omega, motion_state.target_omega);

    init_flag = 1;
    system_delay_ms(PIT_TIMER * 2);
}

void overall_pid_test(void) // distance_x ,distacne_y转vx,vy,注意vx, motion_state.max_speed
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        motion_state.target_x = 3000; // 该值应根据摄像头的can通信不断更新
        motion_state.target_y = 3000; // 该值应根据摄像头的can通信不断更新
    }
    motion_state.target_vx = pid_update(&overall_pid, motion_state.target_x, 0);
    motion_state.target_vy = pid_update(&overall_pid, motion_state.target_y, 0);
    // 调节位置环pid使得vx,vy和陀螺仪pid输出的omega输入到解算时,vx,vy对底盘影响更大
    // 调节位置环pid使得输出的vx,vy在加减速时候不会max_abs_wheel_velocity >  motion_state.max_speed,使得pid可以作用于车的减速过程

    double wheel_speeds[3] = { 0 };
    kinematics_inverse_complete(motion_state.target_vx, motion_state.target_vy, 0, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 轮速环无需死区(后轮相反方向为y轴，顺时针90°为x轴)
    motion_state.wheel_tar_l = wheel_speeds[0];
    motion_state.wheel_tar_r = wheel_speeds[1];
    motion_state.wheel_tar_b = wheel_speeds[2];

    // 轮速环
    mw_motion_update_wheel_speed();
    motion_state.motor_duty_l += pid_update_incremental(&speed_pid_l, motion_state.wheel_tar_l, motion_state.wheel_spd_l);
    motion_state.motor_duty_r += pid_update_incremental(&speed_pid_r, motion_state.wheel_tar_r, motion_state.wheel_spd_r);
    motion_state.motor_duty_b += pid_update_incremental(&speed_pid_b, motion_state.wheel_tar_b, motion_state.wheel_spd_b);

    hal_motor_set_duty_left(motion_state.motor_duty_l);
    hal_motor_set_duty_right(motion_state.motor_duty_r);
    hal_motor_set_duty_back(motion_state.motor_duty_b);

    printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
    char text[64];
    printf("%.2f,%.2f ,%.2f ,%.2f\r\n", motion_state.target_x, motion_state.target_y, motion_state.target_vx, motion_state.target_vy);
    hal_ble_send_string(text);

    init_flag = 1;
    system_delay_ms(PIT_TIMER);
}

void kalman_gyro_test(void)
{
    // sensor_imu_t imu_value;
    static uint8 init_flag = 0;
    static kalman_gyro_t kalman_z = { .last_angle = 0.02f };

    if (!init_flag)
    {
        while (IMU_Init() < 0)
        {
            printf("IMU init failed\r\n");
            if (IMU_Init() == 0)
                break;
        }
        IMU_Check();
        kalman_gyro_init(&kalman_z, 0.001f, 0.5f);
        init_flag = 1;
    }

    imu660ra_get_acc();
    imu660ra_get_gyro();

    // imu_value = (sensor_imu_t){
    //     .accel_x = imu660ra_acc_x,
    //     .accel_y = imu660ra_acc_y,
    //     .accel_z = imu660ra_acc_z,
    //     .gyro_x = imu660ra_gyro_x,
    //     .gyro_y = imu660ra_gyro_y,
    //     .gyro_z = imu660ra_gyro_z,
    // };

    imu660ra_gyro_z = (int16)((imu660ra_gyro_z / 10) * 10);
    float filtered_angle = kalman_gyro_filter(&kalman_z, imu660ra_gyro_transition(imu660ra_gyro_z), PIT_TIMER / 1000.0f);
    float bias = kalman_gyro_get_bias(&kalman_z);

    printf(" %.2f,%.4f,%.2f\r\n",
        filtered_angle, bias, imu660ra_gyro_transition(imu660ra_gyro_z));

    char text[64];
    sprintf(text, "%.2f,%.4f\r\n", filtered_angle, bias);
    hal_ble_send_string(text);

    system_delay_ms(PIT_TIMER);
}

void can_receive_test(void)
{
    static uint8 init_flag = 0;

    if (init_flag == 0)
    {
        uint32 can_clk = Check_CLK_HF2();
        printf("CAN Clock: %lu Hz\n", can_clk);

        if (hal_can_init() < 0)
            printf("CAN init failed\n");
    }
    uint8 ret = hal_can_receive_motion_cmd();
    if (ret)
    {
        printf("CAN Receive: %f ,%f\n", motion_state.target_x, motion_state.target_y);
    }
    system_delay_ms(5);
    init_flag = 1;
}

void display_test(void)
{
    uint8 init_flag = 0;
    if (!init_flag)
    {
        hal_display_init();
        system_delay_ms(100); // 等待初始化完毕
    }
    tft180_show_string(0, 0, "Hello World!");
    system_delay_ms(100000);
    init_flag = 1;
}

void flash_test(void)
{
    uint8 init_flag = 0;
    if (!init_flag)
    {
        hal_flash_init();
        system_delay_ms(100); // 等待初始化完毕
    }
    // 代码测试方法:第一次先烧录以下此处代码并运行,第二次注释后,再次烧录,查看是否显示三个都为0.00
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
    // 代码测试方法:第一次先烧录以上此处代码并运行,第二次注释后,再次烧录,查看是否显示三个都为0.00

    hal_read_data_from_flash();
    printf("flash read angle:kp:%.2f,ki:%.2f,kd:%.2f\r\n", angle_pid_value.kp, angle_pid_value.ki, angle_pid_value.kd);
    printf("flash read spdl:kp:%.2f,ki:%.2f,kd:%.2f\r\n", speed_pid_l_value.kp, speed_pid_l_value.ki, speed_pid_l_value.kd);
    printf("flash read spdr:kp:%.2f,ki:%.2f,kd:%.2f\r\n", speed_pid_r_value.kp, speed_pid_r_value.ki, speed_pid_r_value.kd);
    printf("flash read spdb:kp:%.2f,ki:%.2f,kd:%.2f\r\n", speed_pid_b_value.kp, speed_pid_b_value.ki, speed_pid_b_value.kd);
    printf("flash read maxspd:%.2f\r\n", motion_state.max_speed);
    system_delay_ms(2000);
}
