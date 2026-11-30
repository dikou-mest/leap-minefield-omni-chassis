#ifndef __HAL_PROTOCOL_H__
#define __HAL_PROTOCOL_H__

#include "zf_common_typedef.h"
#include "common_typedef.h"

// ================================ 协议常量定义 ================================
#define PROTOCOL_FRAME_HEADER_0          (0xAAu)
#define PROTOCOL_FRAME_HEADER_1          (0x55u)
#define PROTOCOL_VERSION                 (0x01u)
#define PROTOCOL_NODE_ID_MASTER          (0x01u) // 上位机 Linux 通信中枢 (源地址)
#define PROTOCOL_NODE_ID_CHASSIS         (0x02u) // 本底盘从节点

#define PROTOCOL_MSG_TYPE_ACK            (0x02u) // 显式确认帧 (1 B)
#define PROTOCOL_MSG_TYPE_ESTOP          (0x05u) // 系统级紧急停机/解除帧 (1 B, RELIABLE)
#define PROTOCOL_MSG_TYPE_TELEMETRY      (0x11u) // 底盘遥测状态帧 (36 B, 50Hz, BEST_EFFORT)

#define PROTOCOL_PAYLOAD_LEN_ACK         (1u)
#define PROTOCOL_PAYLOAD_LEN_ESTOP       (1u)
#define PROTOCOL_PAYLOAD_LEN_TELEMETRY   (36u)
#define PROTOCOL_FRAME_OVERHEAD          (9u)
#define PROTOCOL_FRAME_LEN_ACK           (PROTOCOL_FRAME_OVERHEAD + PROTOCOL_PAYLOAD_LEN_ACK)       // 10 字节
#define PROTOCOL_FRAME_LEN_ESTOP         (PROTOCOL_FRAME_OVERHEAD + PROTOCOL_PAYLOAD_LEN_ESTOP)     // 10 字节
#define PROTOCOL_FRAME_TOTAL_LEN         (PROTOCOL_FRAME_OVERHEAD + PROTOCOL_PAYLOAD_LEN_TELEMETRY) // 45 字节

#define PROTOCOL_ESTOP_ACTION_CLEAR      (0x00u) // 解除急停锁存回到 STOP 待命
#define PROTOCOL_ESTOP_ACTION_ASSERT     (0x01u) // 触发急停锁存并停机

#define PROTOCOL_PIT_CH                  (PIT_CH2)
#define PROTOCOL_PUSH_PERIOD_MS          (20)   // 50Hz 推流周期
#define PROTOCOL_IRQ_PRIORITY            (7)    // 最低中断优先级，保证 5ms 运控硬件嵌套抢占

// 故障位图定义
#define PROTOCOL_ERR_BATTERY_LOW         (0x0001u) // 动力电池欠压 (< 14.8V)
#define PROTOCOL_ERR_COMM_LOST           (0x0002u) // 上位机通信失联锁死
#define PROTOCOL_ERR_ENCODER_FAULT       (0x0004u) // 编码器传感器离线/断线
#define PROTOCOL_ERR_IMU_FAULT           (0x0008u) // IMU660RA 异常
#define PROTOCOL_ERR_MOTOR_OVERCURRENT   (0x0010u) // 电机过流/驱动异常
#define PROTOCOL_ERR_ESTOP_ACTIVE        (0x0020u) // 紧急停止激活

#pragma pack(push, 1)

/**
 * @brief 系统级紧急停机与解除载荷结构体 (MsgType = 0x05, 1 字节)
 */
typedef struct
{
    uint8_t action;          // 0x01: 锁存急停, 0x00: 解除急停锁存
} chassis_cmd_estop_payload_t;

/**
 * @brief 显式 ACK 帧载荷结构体 (MsgType = 0x02, 1 字节)
 */
typedef struct
{
    uint8_t acked_seq;       // 被确认可靠帧的 SeqNum
} chassis_ack_payload_t;

/**
 * @brief 显式 ACK 完整通信帧结构体 (10 字节)
 */
typedef struct
{
    uint8_t  header[2];      // 0xAA, 0x55
    uint8_t  version;        // 0x01
    uint8_t  node_id;        // 0x02
    uint8_t  msg_type;       // 0x02
    uint8_t  seq_num;        // 0x00
    uint8_t  payload_len;    // 1
    chassis_ack_payload_t payload;
    uint16_t crc16;
} chassis_ack_frame_t;

/**
 * @brief 底盘遥测有效载荷结构体 (36 字节)
 */
typedef struct
{
    uint32_t uptime_ms;      // 系统启动时间戳 (ms)
    uint8_t  sys_state;      // 当前运行状态 (0:INIT, 1:STOP, 2:RUNNING, 3:ERROR)
    uint8_t  last_cmd_seq;   // 隐式 ACK (最新收到的控制帧序号，无下行时固定 0)
    uint16_t battery_mv;     // 电池电压 (mV, 如 15200 代表 15.20V)
    uint16_t error_flags;    // 故障位图 (Bitmask)
    int16_t  cur_x;          // 里程计估算世界坐标 X (mm)
    int16_t  cur_y;          // 里程计估算世界坐标 Y (mm)
    int16_t  cur_yaw;        // 融合航向角 Yaw (0.1 deg, 量程 -1800 ~ 1800)
    int16_t  cur_vx;         // 正运动学推算车体 X 轴线速度 (mm/s)
    int16_t  cur_vy;         // 正运动学推算车体 Y 轴线速度 (mm/s)
    int16_t  cur_omega;      // 陀螺仪实测 Z 轴角速度 (0.01 rad/s)
    int16_t  wheel_spd[3];   // 三轮实测线速度 [0:左轮L, 1:右轮R, 2:后轮B] (mm/s)
    int16_t  wheel_pwm[3];   // 三轮实际 PWM 占空比 [0:左轮L, 1:右轮R, 2:后轮B] (-10000 ~ 10000)
    uint16_t reserved;       // 预留对齐字节 (固定 0x0000)
} chassis_telemetry_payload_t;

/**
 * @brief 底盘遥测完整通信帧结构体 (45 字节)
 */
typedef struct
{
    uint8_t  header[2];      // 0xAA, 0x55
    uint8_t  version;        // 0x01
    uint8_t  node_id;        // 0x02
    uint8_t  msg_type;       // 0x11
    uint8_t  seq_num;        // 0~255 递增
    uint8_t  payload_len;    // 36
    chassis_telemetry_payload_t payload; // 36 字节有效载荷
    uint16_t crc16;          // 2 字节 CRC-16/CCITT-FALSE (低字节在前，小端)
} chassis_telemetry_frame_t;

#pragma pack(pop)

// ================================ 函数声明 ================================

/**
 * @brief 初始化上下位机通信协议层与推流定时器 (方案 C 调度模型)
 *        配置 PIT_CH2 周期为 20ms，中断路由至 CPUIntIdx5_IRQn，优先级设为最低 7
 */
void hal_protocol_init(void);

/**
 * @brief 打包并发送一帧底盘遥测数据包 (45 字节)
 *        供 PIT_CH2 中断服务函数调用，按配置经 CAN0 分片或 UART0 发送
 */
void hal_protocol_send_telemetry(void);

/**
 * @brief 向协议接收状态机喂入单个字节 (支持 1-Byte Slide 重同步与半窗去重)
 * @param byte 接收到的字节
 */
void hal_protocol_parse_byte(uint8_t byte);

/**
 * @brief 主循环周期调用：从当前激活承载通道 (CAN0 / UART0) 排空字节流并解帧处理
 */
void hal_protocol_poll_rx(void);

/**
 * @brief UART0 中断接收字节入队接口 (仅在 PROTOCOL_UART_BINARY_EN 模式下使用)
 * @param byte 串口硬件 FIFO 读出的字节
 */
void hal_protocol_uart_rx_push(uint8_t byte);

/**
 * @brief 发送显式 ACK 帧 (MsgType = 0x02, 10 字节)
 * @param acked_seq 被确认可靠帧的 SeqNum
 */
void hal_protocol_send_ack(uint8_t acked_seq);

/**
 * @brief CRC-16/CCITT-FALSE 校验计算 (查表法)
 * @param data 待校验数据指针
 * @param length 数据字节长度
 * @return uint16_t 16 位 CRC 校验码
 */
uint16_t hal_protocol_crc16(const uint8_t *data, uint32_t length);

#endif // __HAL_PROTOCOL_H__
