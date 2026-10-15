#include "zf_common_headfile.h"
#include "hal_protocol.h"
#include "app_system.h"
#include "app_config.h"
#include "zf_common_debug.h"
#include "zf_driver_uart.h"
#include "zf_driver_pit.h"
#include "zf_common_interrupt.h"

// CRC-16/CCITT-FALSE 查表 (多项式 0x1021，初始值 0xFFFF，无反转)
// 验证向量："123456789" -> 0x29B1
static const uint16_t s_crc16_table[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};

uint16_t hal_protocol_crc16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < length; ++i)
    {
        crc = (uint16_t)((crc << 8) ^ s_crc16_table[(uint8_t)((crc >> 8) ^ data[i])]);
    }
    return crc;
}

void hal_protocol_init(void)
{
    // 1. 初始化 PIT 通道 2 为 20ms 周期 (50Hz)
    pit_ms_init(PROTOCOL_PIT_CH, PROTOCOL_PUSH_PERIOD_MS);

    // 2. 将 PIT_CH2 的系统中断路由重定向至 CPUIntIdx5_IRQn，并赋予系统最低优先级 7
    // 使得 5ms 运控中断 (CPUIntIdx2_IRQn, 优先级 2) 具备完全的硬件嵌套抢占特权
    cy_stc_sysint_irq_t irq_cfg;
    irq_cfg.sysIntSrc = (cy_en_intr_t)((uint32)tcpwm_0_interrupts_512_IRQn + (uint32)PROTOCOL_PIT_CH);
    irq_cfg.intIdx    = CPUIntIdx5_IRQn;
    irq_cfg.isEnabled = true;

    extern void pit0_ch2_isr(void);
    interrupt_init(&irq_cfg, pit0_ch2_isr, PROTOCOL_IRQ_PRIORITY);

    // 显式确保运控 PIT (CPUIntIdx2_IRQn) 为高优先级 2
    interrupt_set_priority(CPUIntIdx2_IRQn, 2);
}

void hal_protocol_send_telemetry(void)
{
    static uint8_t s_seq = 0;
    static uint32_t s_uptime_ms = 0;
    chassis_telemetry_frame_t frame;

    s_uptime_ms += PROTOCOL_PUSH_PERIOD_MS;

    // 帧头与元数据
    frame.header[0]    = PROTOCOL_FRAME_HEADER_0;
    frame.header[1]    = PROTOCOL_FRAME_HEADER_1;
    frame.version      = PROTOCOL_VERSION;
    frame.node_id      = PROTOCOL_NODE_ID_CHASSIS;
    frame.msg_type     = PROTOCOL_MSG_TYPE_TELEMETRY;
    frame.seq_num      = s_seq++;
    frame.payload_len  = sizeof(chassis_telemetry_payload_t);

    // 有效载荷填充
    frame.payload.uptime_ms    = s_uptime_ms;
    frame.payload.sys_state    = (uint8_t)system_get_state();
    frame.payload.last_cmd_seq = 0;
    frame.payload.battery_mv   = (uint16_t)(g_sys_status.battery_voltag * 1000.0f);

    uint16_t err = 0;
    if (g_sys_status.battery_voltag < BATTERY_VOLTAG_MIN)
    {
        err |= PROTOCOL_ERR_BATTERY_LOW;
    }
    if (g_sys_status.state == SYS_STATE_ERROR)
    {
        err |= PROTOCOL_ERR_ESTOP_ACTIVE;
    }
    frame.payload.error_flags  = err;

    frame.payload.cur_x        = (int16_t)motion_state.distance_x;
    frame.payload.cur_y        = (int16_t)motion_state.distance_y;
    frame.payload.cur_yaw      = (int16_t)(motion_state.current_angle * 10.0f);
    frame.payload.cur_vx       = (int16_t)motion_state.current_vx;
    frame.payload.cur_vy       = (int16_t)motion_state.current_vy;
    frame.payload.cur_omega    = (int16_t)(motion_state.current_omega * 100.0f);

    frame.payload.wheel_spd[0] = (int16_t)motion_state.wheel_spd_l;
    frame.payload.wheel_spd[1] = (int16_t)motion_state.wheel_spd_r;
    frame.payload.wheel_spd[2] = (int16_t)motion_state.wheel_spd_b;

    frame.payload.wheel_pwm[0] = (int16_t)motion_state.motor_duty_l;
    frame.payload.wheel_pwm[1] = (int16_t)motion_state.motor_duty_r;
    frame.payload.wheel_pwm[2] = (int16_t)motion_state.motor_duty_b;

    frame.payload.reserved     = 0;

    // 计算 CRC16：从 Version (Byte 2) 开始计算至 Payload 尾部 (Byte 42)，共 5 + 36 = 41 字节
    frame.crc16 = hal_protocol_crc16((const uint8_t *)&frame.version, 5 + sizeof(chassis_telemetry_payload_t));

    // 调用底层 Debug 串口发送整帧 (45 字节)
    uart_write_buffer(DEBUG_UART_INDEX, (const uint8 *)&frame, sizeof(chassis_telemetry_frame_t));
}
