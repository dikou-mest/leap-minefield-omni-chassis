/*
  本文件用于放置小车工程的引脚与配置宏定义
  注意：中文注释请以 GB2312 保存（编辑器可能需手动设置编码）
  如果官方 SDK / 库中已有对应外设引脚宏，请在此处用注释标明并使用库中的宏。
  下面先给出占位的引脚宏，实际引脚由用户最终分配。
*/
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
#define MOTOR_L_PWM_CH TCPWM_CH31_P10_3 // 左轮 PWM
#define MOTOR_B_PWM_CH TCPWM_CH53_P18_4 // 右轮 PWM
#define MOTOR_R_PWM_CH TCPWM_CH47_P20_3 // 后轮 PWM

// ----------- 编码器配置 -----------
// 编码器索引（占位，使用 zf_driver_encoder.h 中的枚举）
#define ENCODER_L_INDEX TC_CH20_ENCODER // 左轮编码器
#define ENCODER_B_INDEX TC_CH58_ENCODER // 右轮编码器
#define ENCODER_R_INDEX TC_CH27_ENCODER // 后轮编码器

// ----------- 编码器配置 -----------
#define LIN_1 P09_1
#define LIN_2 P10_1
#define RIN_1 P19_4
#define RIN_2 P20_1
#define BIN_1 P18_0
#define BIN_2 P18_2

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

// ============================= 运动学参数配置 =============================
#define WHEEL_R 35.0f        // 轮子半径 (mm) - 需根据实际调整
#define WHEEL_L 140.0f       // 轮子到中心距离 (mm) - 三轮圆周半径 - 需根据实际调整
#define ZONE_VELOCITY 740.0f // PWM死区(PWM输出值)

// ============================= PID 控制器参数 =============================
// PID 输出限制
#define PID_OUTPUT_MAX 1000 // 增量式PID输出限幅(PWM最大可为10000)
#define PID_OUTPUT_MIN -1000

// ============================= 低通滤波配置 =============================
#define FILTER_ALPHA 0.1f // 滤波系数 (0.1-0.3 之间较好)
#define FILTER_GYRO_ALPHA 0.01f
// ============================= 系统超时配置 =============================
#define CAN_CMD_TIMEOUT 3000    // CAN 命令超时时间 (3秒)
#define MOTION_UPDATE_PERIOD 50 // 运动控制更新周期 (ms)

// ============================= 标准电压配置 =============================
#define BATTERY_VOLTAG_MIN 14.0f // 电池最小电压 (V)

// ============================= PIT定时配置 =============================
#define PIT_TIMER 5 // 单位ms

// ============================= 屏幕和蓝牙配置 =============================
#define BLE_MAX_RX_LEN 64 // 蓝牙接收到的一帧最大的数据长度

// ============================= flash配置 =============================
#define FLASH_TEST_ADDR (CY_WFLASH_LG_SBM_BASE + 0x1000) // Work Flash 起始地址 + 4KB
#define PID_OFFSET 10000                                 // 设置PID的偏移量,确保写入flash时PID为正值
// ============================= 调试信息相关宏定义 =============================
#define DEBUG_FLAG 0 // debug串口打印调试信息(115200波特率)

#define BEE_FALG 0 // 是否开启蜂鸣器

#define DISPLAY_FLAG 1 // 是否使用tft屏幕打印调试信息(SPI通信)
// 屏幕、蓝牙的引脚在各自设备驱动（zf_device_ips114.h / zf_device_ble6a20.h）中已有定义

#endif
