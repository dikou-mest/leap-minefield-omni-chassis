// filepath: hal_can.h
// CAN 分量逻辑层 - CAN 通信抽象
// 用于处理 CAN FD 数据收发和消息解析

#ifndef __HAL_CAN_H__
#define __HAL_CAN_H__

// 标准依赖
#include "common_typedef.h"

// ================================ CAN 消息定义 ================================

// CAN 消息 ID 定义 (使用 11 位标准 CAN ID)
#define CAN_MSG_ID_MOTION_CMD 0x100   // 运动控制指令 (飞控 -> 车)
#define CAN_MSG_ID_CALLBACK_CMD 0x101 // 运动状态反馈 (车 -> 飞控)

// ================================ 函数声明 ================================

// CAN 初始化
// 功能: 初始化 CAN 硬件，设置波特率，使能中断
// 返回: 0 成功，-1 失败
int32_t hal_can_init(void);

// CAN 发送数据
// 参数:
//   - frame: CAN 数据帧指针
// 返回: 0 成功，-1 失败
int32_t hal_can_send(can_frame_t *frame);

// CAN 接收数据 (非阻塞)
// 参数:
//   - frame: CAN 数据帧指针，接收数据
// 返回: 1 有新数据，0 无数据，-1 错误
int32_t hal_can_receive(can_frame_t *frame);

// CAN 接收运动控制命令
uint8 hal_can_receive_motion_cmd(void);

// CAN 获取最后接收的错误码
// 返回: 错误码 (0 无错, >0 有错)
uint32_t hal_can_get_error(void);

// CAN 清除接收缓冲区
void hal_can_clear_rx_buffer(void);

// CAN 按 8 字节零元数据分片发送连续字节流 (用于 AA55 协议帧)
// 参数:
//   - id: 发送使用的 11 位标准 CAN ID (如 CAN_MSG_ID_CALLBACK_CMD)
//   - data: 待发送完整协议帧字节流
//   - len: 总字节数 (<= 64, 最多 8 个 CAN 分片)
// 返回: 0 成功，-1 参数非法或 TX 槽位不足
int32_t hal_can_send_stream(uint32_t id, const uint8_t *data, uint32_t len);

// CAN 从字节流 FIFO 读取接收到的分片载荷 (非阻塞)
// 返回: 实际读取字节数
uint32_t hal_can_read_stream(uint8_t *out_buf, uint32_t max_len);

// 测量HFCLK2频率的函数，单位Hz，can总线频率一般即为HFCLK2的频率
uint32_t Check_CLK_HF2(void);

int32_t hal_can_poll_receive(can_frame_t *frame);

#endif // __HAL_CAN_H__