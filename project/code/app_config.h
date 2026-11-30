
#ifndef _APP_CONFIG_H_
#define _APP_CONFIG_H_

#include "common_typedef.h"
// ============================= 硬件引脚配置 =============================

// ----------- ADC 配置 -----------
// 用于电源检测的 ADC 通道
#define POWER_ADC_CHANNEL ADC0_CH03_P06_3

// ----------- GPIO 配置: LED 蜂鸣器 按键 -----------
// LED置1亮，置0灭
#define LED1_PIN P11_1 // LED1 指示灯
#define LED2_PIN P18_5 // LED2 指示灯
#define LED3_PIN P23_4 // LED3 指示灯
// 蜂鸣器为 GPO 输出，置1响，置0不响
#define BUZZER_PIN P07_2 // 蜂鸣器
// 按键相关宏定义于zf_device_key.h中

// ----------- 电机 PWM 通道配置 -----------
// L -- CH20  R -- CH58  B -- 27
// 电机 PWM 通道（占位，需根据实际 CYT4BB PWM 资源分配）
#define MOTOR_B_PWM_CH TCPWM_CH31_P10_3 // 后轮 PWM
#define MOTOR_R_PWM_CH TCPWM_CH47_P20_3 // 右轮 PWM
#define MOTOR_L_PWM_CH TCPWM_CH53_P18_4 // 左轮 PWM

// ----------- 编码器配置 -----------
// 编码器索引（占位，使用 zf_driver_encoder.h 中的枚举）
#define ENCODER_R_INDEX TC_CH20_ENCODER // 右轮编码器
#define ENCODER_L_INDEX TC_CH58_ENCODER // 左轮编码器
#define ENCODER_B_INDEX TC_CH27_ENCODER // 后轮编码器

// ----------- 编码器配置 -----------
#define BIN_1 P09_1
#define BIN_2 P10_1
#define LIN_1 P18_0
#define LIN_2 P18_2
#define RIN_1 P19_4
#define RIN_2 P20_1


// ============================= 硬件引脚配置 =============================

// ============================= CAN 通信配置 =============================
// CAN 使用由 SDK 提供的 canfd 驱动
#define CAN_DEBUG 0
#define CAN_BAUDRATE 500000 // CAN 波特率 500kbps

// CAN 外设时钟 (PCLK_CAN) — 设置为实际 CAN 外设时钟频率（Hz）。
// 80 MHz（HFCLK2 = 80 MHz），可根据 M0 / BSP 时钟配置修改。
#define PCLK_CAN 80000000UL // HFCLK2 = 80 MHz

// can 驱动使用的通道(查阅数据手册,p0.2,p0.3对应can0_channel1)
#define CAN_PORT CY_CANFD0_1_TYPE
#define CAN_GPIO_PRT0 GPIO_PRT0 // 用于GPIO初始化
#define CAN_TX_PIN 2            // 表示在基地址CY_CANFD0_3_TYPE上的P3 端口(即P3_0)
#define CAN_RX_PIN 3
#define CAN_TX_HSIOM HSIOM_SEL_ACT_9        // CAN TX 引脚的 HSIOM 选择 (ACT#9 num:21)查阅芯片手册可得
#define CAN_RX_HSIOM HSIOM_SEL_ACT_9        // CAN RX 引脚的 HSIOM 选择 ,选择引脚复用功能
#define CAN0_IRQn                           // 使能can0中断
#define CAN_USE_ISR CPUIntIdx0_IRQn         // CAN中断接收所映射的中断线(挂载到cpu0总线上)
#define CAN_IRQN canfd_0_interrupts0_1_IRQn // CAN中断向量配置
#define CAN_BYTWIDTH 8                      // CAN数据字节宽度
#define CAN_RESOPND_DELAY_MS 400             // CAN响应延迟时间 (ms)(为了弥补连通域相连的问题，利用惯性延缓响应)(值需要小于500ms,否则越界)
// ============================= CAN 通信配置 =============================

// ============================= 运动学参数配置 =============================
#define WHEEL_R 29.0f        // 轮子半径 (mm) - 需根据实际调整
#define WHEEL_L 140.0f         // 轮子到中心距离 (mm) - 三轮圆周半径 - 需根据实际调整
#define ZONE_VELOCITY 900.0f // PWM死区(PWM输出值)
#define OVERALL_MAX_SPEED 900.0f  // 整体速度最大值 (mm/s) - 需根据实际调整
#define WHEEL_MAX_SPEED 2000.0f // 轮子最大线速度 (mm/s) - 需根据实际调整
#define WHEEL_MAX_ANGULAR_SPEED 900.0f // 轮子最大角速度控制用的线速度 (rad/s) - 需根据实际调整
// ============================= 运动学参数配置 =============================

// ============================= PID 控制器参数 =============================
// PID 输出限制
#define PID_OUTPUT_MAX 5000 // 位置式PID输出限幅(PWM最大可为10000)
#define PID_OUTPUT_MIN -5000
#define K_FEEDFORWARD  2.50f // 前馈增益(用于速度环PID)
#define ANGLE_DEAD_ZONE 1.50f // 角度环死区 (°)
#define MOVING_THRESHOLD 70.00f // 角度环运动检测阈值 (°/s)
#define ANGLE_DEAD_ZONE_OUTPUT 8.00f
// ============================= PID 控制器参数 =============================

// ============================= 低通滤波配置 =============================
#define FILTER_ALPHA 0.1f // 滤波系数 (0.1-0.3 之间较好)
#define FILTER_GYRO_ALPHA 0.01f
// ============================= 低通滤波配置 =============================

// ============================= 系统超时配置 =============================
#define CAN_CMD_TIMEOUT 1.5    // CAN 命令超时时间
#define MOTION_UPDATE_PERIOD 50 // 运动控制更新周期 (ms)
// ============================= 系统超时配置 =============================

// ============================= 标准电压配置 =============================
#define BATTERY_VOLTAG_MIN 14.8f // 电池最小电压 (V)
// ============================= 标准电压配置 =============================

// ============================= PIT定时配置 =============================
#define PIT_TIMER 5 // 单位ms
// ============================= PIT定时配置 =============================

// ============================= 屏幕和蓝牙配置 =============================
#define BLE_MAX_RX_LEN 64 // 蓝牙接收到的一帧最大的数据长度
// ============================= 屏幕和蓝牙配置 =============================

// ============================= flash配置 =============================
#define FLASH_TEST_ADDR (CY_WFLASH_LG_SBM_BASE + 0x1000) // Work Flash 起始地址 + 4KB
#define PID_OFFSET 500                                 // 设置PID的偏移量,确保写入flash时PID为正值
// ============================= flash配置 =============================

// ============================= 调试信息相关宏定义 =============================
#define DEBUG_FLAG 0 // debug串口打印调试信息

#define BEE_FALG 0 // 是否开启蜂鸣器

#define DISPLAY_FLAG 1 // 是否使用tft屏幕打印调试信息(SPI通信)
// 屏幕、蓝牙的引脚在各自设备驱动（zf_device_ips114.h / zf_device_ble6a20.h）中已有定义
// ============================= 调试信息相关宏定义 =============================

// ============================= 上下位机通信协议配置 (方案 C) =============================
#define PROTOCOL_ENABLE              1      // 是否启用上下位机通信协议
#define PROTOCOL_TRANSPORT_CAN       1      // 物理承载: CAN0 (0x100/0x101 @ 500kbps, 8B零元数据分片, 对接 real_gateway)
#define PROTOCOL_TRANSPORT_UART      2      // 物理承载: UART0 (P00_1/P00_0 @ 921600bps, 对接串口直连规范)
#define PROTOCOL_TRANSPORT_MODE      PROTOCOL_TRANSPORT_CAN // 默认使用 CAN0 分片接入网关
#define PROTOCOL_BAUDRATE            921600 // UART0 模式下通信波特率 921600 bps (单帧45字节耗时0.49ms)
#define PROTOCOL_CAN_LEGACY_ASCII    0      // 0: CAN0 仅走 AA55 二进制分片(默认); 1: 切回旧版 8 字节 ASCII 运动指令
#define PROTOCOL_YAW_NORMALIZE_180   1      // 1: 遥测 cur_yaw 归一到 [-1800, 1800](±180.0°); 0: 连续多圈输出
#define BLE_DEBUG_TX_ENABLE          0      // 0: 关闭主循环每拍向 UART_1(9600bps) 阻塞发送字符串; 1: 开启
#define DISPLAY_REFRESH_MS           100    // TFT 屏幕刷新周期 (ms), 避免全量刷屏阻塞协议 ACK 响应

#define PROTOCOL_CAN_BINARY_EN       (PROTOCOL_ENABLE && (PROTOCOL_TRANSPORT_MODE == PROTOCOL_TRANSPORT_CAN) && (!PROTOCOL_CAN_LEGACY_ASCII))
#define PROTOCOL_UART_BINARY_EN      (PROTOCOL_ENABLE && (PROTOCOL_TRANSPORT_MODE == PROTOCOL_TRANSPORT_UART))
// ============================= 上下位机通信协议配置 (方案 C) =============================

// ============================= 陀螺仪算法相关宏定义 =============================
/* ---------- 宏定义配置 ---------- */
// 1. 是否使用编码器辅助判断偏航角零偏 (0: 默认关闭, 仅靠IMU静止检测; 1: 开启)
#define USE_ENCODER_FOR_YAW_BIAS 1

// 2. 是否使用编码器偏航角融合 (0: 默认关闭, 纯IMU; 1: 开启, 编码器推算角速度积分后与IMU互补滤波)
#define USE_ENCODER_FOR_YAW_FUSION 0

// 编码器融合权重: 越大编码器影响越大, 推荐 0.01~0.05
//   weight=0.01: IMU为主, 编码器缓慢修正漂移 (~1.7s时间常数 @5ms周期)
//   weight=0.05: 编码器为主, 快速消除漂移 (~0.1s时间常数)
#define ENCODER_YAW_WEIGHT 0.02f

// 编码器最小角速度阈值 (rad/s): 低于此值不进行融合, 避免静止/极慢速时编码器噪声干扰
#define ENCODER_YAW_MIN_OMEGA 0.005f  // ~0.3°/s

// 兼容 M_PI 宏定义
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
// ============================= 陀螺仪算法相关宏定义 =============================


// ============================= 惯导场地定点配置 =============================
/*
________________________________________________________________________________
|       point1---------------------point2                         point5       |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|        |                           |                               |         |
|       point0                     point3-------------------------point4       |
|_____________________________________car______________________________________|
length: 7000mm
width:  5000mm
移动顺序: point0 -> point1 -> point2 -> point3 -> point4 -> point5 -> point0 -> point1 -> ...
*/
#define POINT_NUM 6 // 场地定点数量(4或6)
#define SIZE_BIAS 500.0f // 场地偏移量 (mm)(四周留空白，避免碰撞)
#define SIZE_LENGTH 7000.0f // 场地长度 (mm)
#define SIZE_WIDTH 5000.0f  // 场地宽度 (mm)

#define START_POINT_X 0 // 起始点X坐标 (mm)
#define START_POINT_Y 0 // 起始点Y坐标 (mm)
// ============================= 惯导场地定点配置 =============================

#endif
