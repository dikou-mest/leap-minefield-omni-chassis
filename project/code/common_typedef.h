#ifndef COMMON_TYPEDEF_H
#define COMMON_TYPEDEF_H

// ======== 此头文件用于定义项目中常用的类型别名和结构体，供全局使用 ========
// ====================== 以避免循环包含的情况从而导致编译错误 ======================
#include "zf_common_headfile.h" // 包含公共头文件，确保常用类型定义可用

// ================================ 菜单相关结构体 ================================
typedef enum
{
    SCREEN_MODE_HOME = 0,
    SCREEN_MODE_PARAMS,
    SCREEN_MODE_DEBUG
} screen_mode_t;

// 系统运行状态定义
typedef enum
{
    SYS_STATE_INIT = 0, // 初始化
    SYS_STATE_STOP,     // 停止
    SYS_STATE_RUNNING,  // 运行
    SYS_STATE_ERROR     // 错误
} sys_state_t;

// 系统全局状态
typedef struct
{
    sys_state_t state;         // 系统状态
    float battery_voltag;      // 电池电压
    screen_mode_t screen_mode; // tft屏幕调节

    // 系统时间(可用tick - last_tick简易定时)
    uint32_t tick;                  // 系统时钟 (ms)
    uint32_t last_tick;             // 上一时刻系统时钟(用于处理system_getval()返回值中uint32的溢出问题)
    uint32_t buzzer_last_tick;      // 上一时刻的蜂鸣器时间(用于处理蜂鸣器响时间)
    uint32_t can_receive_last_tick; // 上一帧CAN接收时间,用于丢失can慢行处理

    // 系统状态标志位
    uint32_t flash_read_flag; // 是否从flash读取参数(0:不读,1:读)
    uint8 screen_show;        // 是否显示spi屏幕(0:显示,1:不显示)
    bool init_ready;         // 在惯导定点时进行初始化标志位(0:未初始化,1:已初始化)，can接收则置false

    // 上下位机通信与安全状态标志
    volatile uint8 estop_latched;   // 0x05 软件急停锁存标志 (0:未锁存, 1:已锁存, 仅 0x05(0x00) 可清)
    volatile uint8 imu_fault;       // IMU 初始化/通信故障标志 (0:正常, 1:异常)
    volatile uint8 last_cmd_seq;    // 最新成功执行的下行命令帧 SeqNum (诊断字段)
} system_status_t;

// ================================ 运动控制状态结构体 ================================

typedef struct
{
    // 当前距离(x,y轴绝对距离)(来自can指令) -- (current_x,current_y = 0,0)
    float target_x; // 目标x轴距离 mm
    float target_y; // 目标y轴距离 mm
    float temp_x;   // 临时x轴距离 mm (用于定时器中间变量)
    float temp_y;   // 临时y轴距离 mm (用于定时器中间变量)

    // 当前角度(z轴角度) -- 默认目标角度0
    float target_angle; // 目标角度 deg
    float current_angle;
    float current_omega; // 角速度环控制变量
    float current_wheel2omega; // 由编码器推得得的当前角速度

    // 当前全向底盘的速度(仅用于运动解算和惯导实现，pid计算不直接使用)
    float current_vx;
    float current_vy;

    // 速度指令
    float target_vx;    // 水平速度指令 mm/s
    float target_vy;    // 竖直速度指令 mm/s
    float target_omega; // 旋转角速度指令 deg/s

    // 三轮目标速度 (由运动学逆解得到,纯平移部分)
    double wheel_tar_l; // 左轮目标速度
    double wheel_tar_r; // 右轮目标速度
    double wheel_tar_b; // 后轮目标速度

    // 三轮目标速度 (由运动学逆解得到,纯自旋部分)
    double wheel_angle2tar_l; // 左轮目标速度
    double wheel_angle2tar_r; // 右轮目标速度
    double wheel_angle2tar_b; // 后轮目标速度

    // 三轮当前速度 (由编码器得到)
    float wheel_spd_l; // 左轮当前速度
    float wheel_spd_r; // 右轮当前速度
    float wheel_spd_b; // 后轮当前速度

    // 三轮 PWM 占空比输出 (由 PID 计算得到)
    int32 motor_duty_l; // 左轮 PWM 占空比
    int32 motor_duty_r; // 右轮 PWM 占空比
    int32 motor_duty_b; // 后轮 PWM 占空比

    // 三轮实际下发 PWM 占空比 (含前馈并限幅至 -10000~10000, 用于遥测上报)
    int32 actual_pwm_l; // 左轮实际下发 PWM
    int32 actual_pwm_r; // 右轮实际下发 PWM
    int32 actual_pwm_b; // 后轮实际下发 PWM

    // 运行状态
    uint8 can_receive; // 是否在运动

    // 最大允许速度
    float max_speed;

    // 移动距离
    float distance_x;   //  与陀螺仪融合得出，在真实世界中的X坐标
    float distance_y;   //  与陀螺仪融合得出，在真实世界中的Y坐标

} motion_state_t;

// ================================ 二阶滤波器 (低通) ================================
typedef struct
{
    float alpha;      // 滤波系数 (0.0-1.0)
    float prev_value; // 上一次输出
} low_pass_filter_t;

// ================================ PID 控制器结构体 ================================

typedef struct pid_controller_s
{
    float kp; // 比例系数
    float ki; // 积分系数
    float kd; // 微分系数

    float target;  // 目标值
    float current; // 当前值

    float error;           // 当前误差
    float error_prev;      // 上一次误差
    float error_prev_prev; // 上一次误差
    float error_sum;       // 误差累积 (积分)

    float output;     // 输出值
    float output_max; // 输出最大值限幅
    float output_min; // 输出最小值限幅
} pid_controller_t;

typedef struct pid_value_s
{
    float kp;
    float ki;
    float kd;
} pid_value_t; // 用于传入pid值，调参可用

// ================================ imu660a 相关结构体 ================================
typedef struct
{
    float gyro_x;  // 陀螺仪X轴 (deg/s)
    float gyro_y;  // 陀螺仪Y轴 (deg/s)
    float gyro_z;  // 陀螺仪Z轴 (deg/s)
    float accel_x; // 加速度计X轴 (m/s^2)
    float accel_y; // 加速度计Y轴 (m/s^2)
    float accel_z; // 加速度计Z轴 (m/s^2)
} sensor_imu_t;

// ================================ CAN 相关结构体 ================================
typedef struct
{
    uint32_t id;     // CAN 消息 ID
    uint8_t dlc;     // 数据长度 4位(二进制表示，限1-8)
    uint8_t data[8]; // 数据内容(支持0-8字节)
} can_frame_t;

// ================================ 队列结构体定义 ================================
typedef struct {
    float data[500]; // 存储队列元素的数组
    uint16 head;  // 出队位置
    uint16 tail;  // 入队位置
    uint16 count; // 队列中元素的个数
} queue_t;

#include "app_config.h" //结构体以及枚举变量前向定义，防止循环包含问题
#include "app_system.h"

#endif