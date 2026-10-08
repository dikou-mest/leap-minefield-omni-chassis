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
        printf("hello_world\r\n"); // 涓插彛娴嬭瘯
        break;
    case TEST_KEY:
        key_test(); // 鎸夐敭娴嬭瘯
        break;
    case TEST_BUZZER:
        buzzer_test(); // 铚傞福鍣ㄦ祴璇�
        break;
    case TEST_ADC:
        adc_test(); // ADC娴嬭瘯
        break;
    case TEST_BLE:
        bluetooth_test(); // 钃濈墮娴嬭瘯
        break;
    case TEST_ENCODER:
        encoder_test(); // 缂栫爜鍣ㄦ祴璇�
        break;
    case TEST_MOTOR:
        motor_test(); // 鐢垫満娴嬭瘯
        break;
    case B_TEST_RATE_PID:
        back_rate_pid_test(); // 閫熷害PID娴嬭瘯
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
    case TEST_CAN:
        can_receive_test();
        break;
    case TEST_DISPLAY:
        display_test();
        break;
    case TEST_FLASH:
        flash_test();
        break;
    case TEST_DISTANCE:
        distance_test();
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

// 左右后 ->右后左
void encoder_test(void) // 鐢ㄤ簬娴嬭瘯鍚庤疆
{

    static uint8 init_flag = 0;
    static float angle_l = 0, angle_r = 0, angle_b = 0;
    static float speed_l = 0, speed_r = 0, speed_b = 0;
    float omega_l = 0, omega_r = 0, omega_b = 0;
    if (!init_flag)
        hal_encoder_init();
    // mw_motion_update_wheel_speed();
    // printf("speed_b : %.2f\r\n", motion_state.wheel_spd_b);

    int encoder_l = hal_encoder_get_count_left();                                          // 鑾峰彇缂栫爜鍣ㄧ殑鑴夊啿鏁�
    int encoder_b = hal_encoder_get_count_back();                                          // 鑾峰彇缂栫爜鍣ㄧ殑鑴夊啿鏁�
    int encoder_r = hal_encoder_get_count_right();                                          // 鑾峰彇缂栫爜鍣ㄧ殑鑴夊啿鏁�

    speed_l = (float)(encoder_l * 2 * PI * WHEEL_R * 1000 / (4 * 1024 * 1 * PIT_TIMER)); // 绾块€熷害mm/s
    omega_l = encoder_l * 360.0000 / (4 * 1024 * 1 * PIT_TIMER);                             // 瑙掗€熷害 = 鑴夊啿鏁� * 360 / (鍑忛€熸瘮 * 鍒嗚鲸鐜� * 鍒嗛�戞暟 * PIT_TIMER)(o/ms)
    angle_l += omega_l * PIT_TIMER;

    speed_r = (float)(encoder_r * 2 * PI * WHEEL_R * 1000 / (4 * 1024 * 1 * PIT_TIMER)); // 绾块€熷害mm/s
    omega_r = encoder_r * 360.0000 / (4 * 1024 * 1 * PIT_TIMER);                             // 瑙掗€熷害 = 鑴夊啿鏁 * 360 / (鍑忛€熸瘮 * 鍒嗚鲸鐜 * 鍒嗛戞暟 * PIT_TIMER)(o/ms)
    angle_r += omega_r * PIT_TIMER;

    speed_b = (float)(encoder_b * 2 * PI * WHEEL_R * 1000 / (4 * 1024 * 1 * PIT_TIMER)); // 绾块€熷害mm/s
    omega_b = encoder_b * 360.0000 / (4 * 1024 * 1 * PIT_TIMER);                             // 瑙掗€熷害 = 鑴夊啿鏁 * 360 / (鍑忛€熸瘮 * 鍒嗚鲸鐜 * 鍒嗛戞暟 * PIT_TIMER)(o/ms)
    angle_b += omega_b * PIT_TIMER;



    printf("l:angle : %f ,speed = %f ,dis = %f\r\n", angle_l, speed_l, angle_l * WHEEL_R);
    printf("r:angle : %f ,speed = %f ,dis = %f\r\n", angle_r, speed_r, angle_r * WHEEL_R);
    printf("b:angle : %f ,speed = %f ,dis = %f\r\n\r\n\r\n", angle_b, speed_b, angle_b * WHEEL_R);
    system_delay_ms(PIT_TIMER);
    init_flag = 1;
}
// 左后右 --> 后左右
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

// 杞�瀛愯浆鍔ㄤ互椤烘椂閽堣浆鍔ㄤ负姝ｆ柟鍚�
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
void left_rate_pid_test(void)
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        motion_state.wheel_tar_l = 700.00; // 鏈€澶�1000mm/s
    }
    // 璁＄畻杞�閫� PID 杈撳嚭wheel_spd_l
    // 灏嗚�＄畻寰楀埌鐨� PWM 鍗犵┖姣旇緭鍑哄埌鐢垫満
    mw_motion_update_wheel_speed();
    float ff_l = K_FEEDFORWARD * motion_state.wheel_tar_l;

    // // 绉�鍒嗗垎绂�
    // if (fabs(motion_state.wheel_spd_l - motion_state.wheel_tar_l) > fabs(motion_state.wheel_tar_l * 0.50f))   // 璇�宸�杈冨ぇ锛屼緷闈犲墠棣�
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
/* ---------- 娴嬭瘯鍑芥暟 ---------- */
void imu660_test(void)
{
    sensor_imu_t imu_value;
    static uint8 init_flag = 0;
    float z_omega = 0;

    if (!init_flag)
    {
        // 1. 鍒濆�嬪寲 IMU
        while (IMU_Init() < 0)
        {
            printf("IMU init failed\r\n");
            if (IMU_Init() == 0)
                break;
        }

        // 2. 涓婄數鑷�妫€
        IMU_Check();

        // 3. 娓呴浂杞�閫�
        motion_state.wheel_spd_l = 0;
        motion_state.wheel_spd_r = 0;
        motion_state.wheel_spd_b = 0;
        motion_state.current_wheel2omega = 0.0f;

        // 4. 绋冲畾寤舵椂
        system_delay_ms(1000);

        // 5. 棰勮繍琛屼娇鍙傛暟鏀舵暃
        for (int i = 0; i < 200; i++)
        {
            imu660ra_get_acc();
            imu660ra_get_gyro();

            // 銆愪慨鏀圭偣銆戠Щ闄や簡鍘熶唬鐮佺牬鍧忕簿搴︾殑 /10*10 鏁存暟鎴�鏂�锛岃繕鍘熺函鍑€鏁版嵁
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

        // 6. 璁惧綋鍓嶆湞鍚戜负 0 搴�
        IMU_ReInit();

        init_flag = 1;
    }

    // 7. 姝ｅ紡杩愯��
    imu660ra_get_acc();
    imu660ra_get_gyro();

    // 銆愪慨鏀圭偣銆戠Щ闄や簡鍘熶唬鐮佺牬鍧忕簿搴︾殑 /10*10 鏁存暟鎴�鏂�
    imu_value = (sensor_imu_t){
        .accel_x = imu660ra_acc_x,
        .accel_y = imu660ra_acc_y,
        .accel_z = imu660ra_acc_z,
        .gyro_x = imu660ra_gyro_x,
        .gyro_y = imu660ra_gyro_y,
        .gyro_z = imu660ra_gyro_z,
    };

    // 鐜板湪鐨� z_angle 宸茬粡鏄�鏍囧噯鐨勮�掑害(掳)浜�
    float z_angle = attitude_update_quat_yaw_integrate_optimized(&imu_value, &z_omega, PIT_TIMER / 1000.0f);
    printf("%.2f\r\n", z_angle);
    system_delay_ms(PIT_TIMER);
}

// 鏁翠綋閫熷害绾︽潫鏉′欢:
// Vy = +- motion_state.max_speed
// (鏍瑰彿3)/2 * Vx + 1/2Vy= +- motion_state.max_speed
// (鏍瑰彿3)/2 * Vy + 1/2Vx= +- motion_state.max_speed
// 涔熷繀椤婚�勭暀閮ㄥ垎澶氫綑閫熷害,浣垮緱鍏跺彲浠ョ害鏉熻�掑害
// 鍥犳�� Vx ,Vy浼犲叆鍓嶅簲璇ヤ緷鐓ф敼绾︽潫鏉′欢杩涜�屽�勭悊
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
    static uint8 wheel_moving = false; // 轮子是否已经转起来了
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

        // 清轮速（防止残留值影响 ZUPT 的 encoder 静止判断）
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

        // ========== 原 angle_pid_test 的其余初始化 ==========
        mw_motion_init();
        hal_encoder_init();
        hal_motor_init();
        hal_ble_init();
        motion_state.max_speed = WHEEL_MAX_SPEED;

        init_flag = 1;
    }

    // ========== 同 imu660_test：读取 IMU 并获取角度 ==========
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

    // ========== 原角度环逻辑 ==========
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

    // 轮速环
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

void overall_pid_test(void) // distance_x ,distacne_y杞瑅x,vy,娉ㄦ剰vx, motion_state.max_speed
{
    static uint8 init_flag = 0;
    if (!init_flag)
    {
        mw_motion_init();
        motion_state.target_x = 0; // 璇ュ€煎簲鏍规嵁鎽勫儚澶寸殑can閫氫俊涓嶆柇鏇存柊
        motion_state.target_y = 500; // 璇ュ€煎簲鏍规嵁鎽勫儚澶寸殑can閫氫俊涓嶆柇鏇存柊
    }
    motion_state.target_vx = pid_update(&overall_pid, motion_state.target_x, 0);
    motion_state.target_vy = pid_update(&overall_pid, motion_state.target_y, 0);
    // 璋冭妭浣嶇疆鐜痯id浣垮緱vx,vy鍜岄檧铻轰华pid杈撳嚭鐨刼mega杈撳叆鍒拌В绠楁椂,vx,vy瀵瑰簳鐩樺奖鍝嶆洿澶�
    // 璋冭妭浣嶇疆鐜痯id浣垮緱杈撳嚭鐨剉x,vy鍦ㄥ姞鍑忛€熸椂鍊欎笉浼歮ax_abs_wheel_velocity >  motion_state.max_speed,浣垮緱pid鍙�浠ヤ綔鐢ㄤ簬杞︾殑鍑忛€熻繃绋�

    double wheel_speeds[3] = { 0 };
    kinematics_inverse_complete(motion_state.target_vx, motion_state.target_vy, 0, WHEEL_L, WHEEL_R, wheel_speeds, (double)motion_state.max_speed); // 杞�閫熺幆鏃犻渶姝诲尯(鍚庤疆鐩稿弽鏂瑰悜涓簓杞达紝椤烘椂閽�90掳涓簒杞�)
    motion_state.wheel_tar_l = wheel_speeds[0];
    motion_state.wheel_tar_r = wheel_speeds[1];
    motion_state.wheel_tar_b = wheel_speeds[2];

    // 杞�閫熺幆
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
        system_delay_ms(100); // 绛夊緟鍒濆�嬪寲瀹屾瘯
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
        system_delay_ms(100); // 绛夊緟鍒濆�嬪寲瀹屾瘯
    }
    // 浠ｇ爜娴嬭瘯鏂规硶:绗�涓€娆″厛鐑у綍浠ヤ笅姝ゅ�勪唬鐮佸苟杩愯��,绗�浜屾�℃敞閲婂悗,鍐嶆�＄儳褰�,鏌ョ湅鏄�鍚︽樉绀轰笁涓�閮戒负0.00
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
    // 浠ｇ爜娴嬭瘯鏂规硶:绗�涓€娆″厛鐑у綍浠ヤ笂姝ゅ�勪唬鐮佸苟杩愯��,绗�浜屾�℃敞閲婂悗,鍐嶆�＄儳褰�,鏌ョ湅鏄�鍚︽樉绀轰笁涓�閮戒负0.00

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