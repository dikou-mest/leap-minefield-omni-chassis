#include "zf_common_headfile.h"
#include "hal_protocol.h"
#include "hal_can.h"
#include "mw_motion.h"
#include "mw_interrupt.h"
#include "app_system.h"
#include "app_config.h"
#include "zf_common_debug.h"
#include "zf_common_fifo.h"
#include "zf_common_function.h"
#include "zf_common_interrupt.h"
#include "zf_driver_uart.h"
#include "zf_driver_pit.h"
#include "zf_driver_timer.h"
#include <math.h>

#define PROTOCOL_PARSE_BUF_SIZE     (128u)
#define PROTOCOL_MAX_RX_PAYLOAD     (64u)
#define PROTOCOL_RX_FIFO_SIZE       (512u)
#define PROTOCOL_TIMER_WRAP_US      (0x20000000UL) // 32位硬件计时器 8MHz 转微秒的精确回绕模 (2^32 / 8)

static uint8_t s_rx_parse_buf[PROTOCOL_PARSE_BUF_SIZE];
static uint32_t s_rx_buf_len = 0u;
static uint8_t s_has_received_reliable = 0u;
static uint8_t s_last_reliable_seq = 0u;
static uint8_t s_tx_seq = 0u;

static uint32 s_last_timer_us = 0u;
static uint32 s_uptime_ms = 0u;
static uint32 s_uptime_us_rem = 0u;

#if PROTOCOL_UART_BINARY_EN
static uint8 s_uart_rx_fifo_buf[PROTOCOL_RX_FIFO_SIZE];
static fifo_struct s_uart_rx_fifo;
static volatile uint8 s_uart_rx_ready = 0u;
#endif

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

static int16_t hal_protocol_clamp_i16(float val)
{
    int32 rounded = (val >= 0.0f) ? (int32)(val + 0.5f) : (int32)(val - 0.5f);
    return (int16_t)func_limit_ab(rounded, -32768, 32767);
}

static int16_t hal_protocol_clamp_pwm(int32 val)
{
    return (int16_t)func_limit(val, 10000);
}

#if PROTOCOL_YAW_NORMALIZE_180
static int16_t hal_protocol_normalize_yaw_deci_deg(float angle_deg)
{
    float wrapped = fmodf(angle_deg, 360.0f);
    if (wrapped > 180.0f)
    {
        wrapped -= 360.0f;
    }
    else if (wrapped < -180.0f)
    {
        wrapped += 360.0f;
    }
    int32 scaled = (wrapped >= 0.0f) ? (int32)(wrapped * 10.0f + 0.5f) : (int32)(wrapped * 10.0f - 0.5f);
    return (int16_t)func_limit_ab(scaled, -1800, 1800);
}
#endif

static uint8_t hal_protocol_is_best_effort(uint8_t msg_type)
{
    return (uint8_t)(msg_type == 0x10u ||
                     msg_type == 0x11u ||
                     msg_type == 0x12u ||
                     msg_type == 0x20u ||
                     msg_type == PROTOCOL_MSG_TYPE_ACK);
}

static uint32_t hal_protocol_update_uptime_ms(void)
{
    uint32 now_us = timer_get(TC_TIME2_CH0);
    uint32 delta_us = (uint32)((now_us - s_last_timer_us) & (PROTOCOL_TIMER_WRAP_US - 1UL));
    s_last_timer_us = now_us;

    uint32 total_us = s_uptime_us_rem + delta_us;
    s_uptime_ms += (uint32)(total_us / 1000UL);
    s_uptime_us_rem = (uint32)(total_us % 1000UL);
    return (uint32_t)s_uptime_ms;
}

static int32_t hal_protocol_tx_frame(const uint8_t *buf, uint32_t len, uint8_t from_main_ctx)
{
    if (buf == NULL || len == 0u)
    {
        return -1;
    }

#if PROTOCOL_CAN_BINARY_EN
    (void)from_main_ctx;
    return hal_can_send_stream(CAN_MSG_ID_CALLBACK_CMD, buf, len);
#elif PROTOCOL_UART_BINARY_EN
    if (from_main_ctx)
    {
        // 主循环发送 10B ACK 时短暂屏蔽 PIT_CH2 抢占，防止与 20ms 遥测发送交织破坏帧边界
        uint32 primask = interrupt_global_disable();
        uart_write_buffer(DEBUG_UART_INDEX, (const uint8 *)buf, len);
        interrupt_global_enable(primask);
    }
    else
    {
        // PIT_CH2(Pri 7) 中发送遥测时不关全局中断，保留 5ms 运控(Pri 2)与 UART RX(Pri 5)抢占能力
        uart_write_buffer(DEBUG_UART_INDEX, (const uint8 *)buf, len);
    }
    return 0;
#else
    (void)from_main_ctx;
    return 0;
#endif
}

static void hal_protocol_handle_estop(uint8_t seq, const chassis_cmd_estop_payload_t *estop)
{
    if (estop == NULL)
    {
        return;
    }

    if (estop->action == PROTOCOL_ESTOP_ACTION_ASSERT)
    {
        uint32 primask = interrupt_global_disable();
        g_sys_status.estop_latched = 1u;
        g_sys_status.last_cmd_seq = seq;
        motion_running = 0u;
        motion_state.target_x = 0.0f;
        motion_state.target_y = 0.0f;
        motion_state.temp_x = 0.0f;
        motion_state.temp_y = 0.0f;
        motion_state.can_receive = 0u;
        interrupt_global_enable(primask);

        mw_motion_emergency_stop();
        system_set_state(SYS_STATE_ERROR);
    }
    else if (estop->action == PROTOCOL_ESTOP_ACTION_CLEAR)
    {
        uint32 primask = interrupt_global_disable();
        g_sys_status.estop_latched = 0u;
        g_sys_status.last_cmd_seq = seq;
        motion_running = 0u;
        motion_state.target_x = 0.0f;
        motion_state.target_y = 0.0f;
        motion_state.temp_x = 0.0f;
        motion_state.temp_y = 0.0f;
        motion_state.can_receive = 0u;
        interrupt_global_enable(primask);

        mw_motion_emergency_stop();
        // 仅在无其它持久硬件故障时回到 STOP 安全待命态，严禁直接自动复跑
        if (g_sys_status.battery_voltag >= BATTERY_VOLTAG_MIN && g_sys_status.imu_fault == 0u)
        {
            system_set_state(SYS_STATE_STOP);
        }
    }
    // 未定义 action 值: 不变更运行状态，由调用方照常回送 0x02 ACK 防止网关 ARQ EXHAUSTED 断链
}

void hal_protocol_init(void)
{
    // CRC-16/CCITT-FALSE 上电自检: ASCII "123456789" 必须等于 0x29B1
    // 不调用 zf_assert()，防止往 UART0 输出 ASCII 文本污染总线
    static const uint8_t test_vec[] = "123456789";
    if (hal_protocol_crc16(test_vec, 9u) != 0x29B1u)
    {
        while (1)
        {
        }
    }

    s_rx_buf_len = 0u;
    s_has_received_reliable = 0u;
    s_last_reliable_seq = 0u;
    s_tx_seq = 0u;

    uint32 boot_us = timer_get(TC_TIME2_CH0);
    s_last_timer_us = boot_us;
    s_uptime_ms = (uint32)(boot_us / 1000UL);
    s_uptime_us_rem = (uint32)(boot_us % 1000UL);

#if PROTOCOL_UART_BINARY_EN
    s_uart_rx_ready = 0u;
    fifo_init(&s_uart_rx_fifo, FIFO_DATA_8BIT, s_uart_rx_fifo_buf, PROTOCOL_RX_FIFO_SIZE);
    uart_init(DEBUG_UART_INDEX, PROTOCOL_BAUDRATE, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    uart_rx_interrupt(DEBUG_UART_INDEX, 1);
    s_uart_rx_ready = 1u;
#endif

    // 1. 初始化 PIT 通道 2 为 20ms 周期 (50Hz)，先暂停计数再重映射中断线
    pit_ms_init(PROTOCOL_PIT_CH, PROTOCOL_PUSH_PERIOD_MS);
    pit_disable(PROTOCOL_PIT_CH);

    // 2. 将 PIT_CH2 重定向至 CPUIntIdx5_IRQn (最低优先级 7)，确保 5ms 运控随时硬件抢占
    cy_stc_sysint_irq_t irq_cfg;
    irq_cfg.sysIntSrc = (cy_en_intr_t)((uint32)tcpwm_0_interrupts_512_IRQn + (uint32)PROTOCOL_PIT_CH);
    irq_cfg.intIdx    = CPUIntIdx5_IRQn;
    irq_cfg.isEnabled = true;

    extern void pit0_ch2_isr(void);
    interrupt_init(&irq_cfg, pit0_ch2_isr, PROTOCOL_IRQ_PRIORITY);
    pit_isr_flag_clear(PROTOCOL_PIT_CH);
    pit_enable(PROTOCOL_PIT_CH);
}

void hal_protocol_uart_rx_push(uint8_t byte)
{
#if PROTOCOL_UART_BINARY_EN
    if (s_uart_rx_ready)
    {
        fifo_write_element(&s_uart_rx_fifo, byte);
    }
#else
    (void)byte;
#endif
}

void hal_protocol_send_ack(uint8_t acked_seq)
{
    chassis_ack_frame_t ack;
    ack.header[0]         = PROTOCOL_FRAME_HEADER_0;
    ack.header[1]         = PROTOCOL_FRAME_HEADER_1;
    ack.version           = PROTOCOL_VERSION;
    ack.node_id           = PROTOCOL_NODE_ID_CHASSIS;
    ack.msg_type          = PROTOCOL_MSG_TYPE_ACK;
    ack.seq_num           = 0u;
    ack.payload_len       = PROTOCOL_PAYLOAD_LEN_ACK;
    ack.payload.acked_seq = acked_seq;
    ack.crc16             = hal_protocol_crc16((const uint8_t *)&ack.version, 5u + PROTOCOL_PAYLOAD_LEN_ACK);

    hal_protocol_tx_frame((const uint8_t *)&ack, sizeof(ack), 1u);
}

void hal_protocol_parse_byte(uint8_t byte)
{
    if (s_rx_buf_len >= PROTOCOL_PARSE_BUF_SIZE)
    {
        memmove(s_rx_parse_buf, s_rx_parse_buf + 1, s_rx_buf_len - 1u);
        s_rx_buf_len--;
    }
    s_rx_parse_buf[s_rx_buf_len++] = byte;

    while (s_rx_buf_len >= 2u)
    {
        // 1. 帧头同步搜索
        if (s_rx_parse_buf[0] != PROTOCOL_FRAME_HEADER_0 || s_rx_parse_buf[1] != PROTOCOL_FRAME_HEADER_1)
        {
            uint32_t next_aa = 1u;
            while (next_aa < s_rx_buf_len && s_rx_parse_buf[next_aa] != PROTOCOL_FRAME_HEADER_0)
            {
                next_aa++;
            }
            memmove(s_rx_parse_buf, s_rx_parse_buf + next_aa, s_rx_buf_len - next_aa);
            s_rx_buf_len -= next_aa;
            continue;
        }

        // 2. 等待固定头齐备 (7 字节)
        if (s_rx_buf_len < 7u)
        {
            break;
        }

        uint8_t version     = s_rx_parse_buf[2];
        uint8_t node_id     = s_rx_parse_buf[3];
        uint8_t msg_type    = s_rx_parse_buf[4];
        uint8_t seq_num     = s_rx_parse_buf[5];
        uint8_t payload_len = s_rx_parse_buf[6];

        // 3. 基础属性与 NodeID 校验 (协议中 NodeID 为发送方 Master 0x01)
        if (version != PROTOCOL_VERSION || node_id != PROTOCOL_NODE_ID_MASTER || payload_len > PROTOCOL_MAX_RX_PAYLOAD)
        {
            memmove(s_rx_parse_buf, s_rx_parse_buf + 1, s_rx_buf_len - 1u);
            s_rx_buf_len--;
            continue;
        }

        if (msg_type == PROTOCOL_MSG_TYPE_ESTOP)
        {
            if (payload_len != PROTOCOL_PAYLOAD_LEN_ESTOP)
            {
                memmove(s_rx_parse_buf, s_rx_parse_buf + 1, s_rx_buf_len - 1u);
                s_rx_buf_len--;
                continue;
            }
        }
        else
        {
            // 非当前节点处理的功能字: 仅滑动 1 字节防假帧头锁死
            memmove(s_rx_parse_buf, s_rx_parse_buf + 1, s_rx_buf_len - 1u);
            s_rx_buf_len--;
            continue;
        }

        // 4. 等待整帧收齐 (9 + PayloadLen 字节)
        uint32_t total_frame_len = 7u + payload_len + 2u;
        if (s_rx_buf_len < total_frame_len)
        {
            break;
        }

        // 5. CRC16-CCITT-FALSE 校验 (小端输出)
        uint16_t rx_crc = (uint16_t)s_rx_parse_buf[7u + payload_len] |
                          ((uint16_t)s_rx_parse_buf[8u + payload_len] << 8);
        uint16_t calc_crc = hal_protocol_crc16(&s_rx_parse_buf[2], 5u + payload_len);

        if (rx_crc != calc_crc)
        {
            memmove(s_rx_parse_buf, s_rx_parse_buf + 1, s_rx_buf_len - 1u);
            s_rx_buf_len--;
            continue;
        }

        // 6. 可靠性分流、半窗去重与 ACK 回复
        if (!hal_protocol_is_best_effort(msg_type))
        {
            uint8_t diff = (uint8_t)(seq_num - s_last_reliable_seq);
            uint8_t is_new_data = (uint8_t)(!s_has_received_reliable || (diff > 0u && diff < 128u));
            if (is_new_data)
            {
                s_has_received_reliable = 1u;
                s_last_reliable_seq = seq_num;
                if (msg_type == PROTOCOL_MSG_TYPE_ESTOP)
                {
                    chassis_cmd_estop_payload_t estop;
                    memcpy(&estop, &s_rx_parse_buf[7], PROTOCOL_PAYLOAD_LEN_ESTOP);
                    hal_protocol_handle_estop(seq_num, &estop);
                }
            }
            // 无论新帧还是重传副本均须回送 0x02 ACK
            hal_protocol_send_ack(seq_num);
        }

        memmove(s_rx_parse_buf, s_rx_parse_buf + total_frame_len, s_rx_buf_len - total_frame_len);
        s_rx_buf_len -= total_frame_len;
    }
}

void hal_protocol_poll_rx(void)
{
    uint8_t rx_chunk[64];

#if PROTOCOL_CAN_BINARY_EN
    uint32_t read_len = 0u;
    do
    {
        read_len = hal_can_read_stream(rx_chunk, sizeof(rx_chunk));
        for (uint32_t i = 0u; i < read_len; i++)
        {
            hal_protocol_parse_byte(rx_chunk[i]);
        }
    } while (read_len == sizeof(rx_chunk));
#elif PROTOCOL_UART_BINARY_EN
    uint32 read_len = 0u;
    do
    {
        uint32 primask = interrupt_global_disable();
        read_len = fifo_used(&s_uart_rx_fifo);
        if (read_len > sizeof(rx_chunk))
        {
            read_len = sizeof(rx_chunk);
        }
        if (read_len > 0u)
        {
            fifo_read_buffer(&s_uart_rx_fifo, rx_chunk, &read_len, FIFO_READ_AND_CLEAN);
        }
        interrupt_global_enable(primask);

        for (uint32 i = 0u; i < read_len; i++)
        {
            hal_protocol_parse_byte(rx_chunk[i]);
        }
    } while (read_len == sizeof(rx_chunk));
#endif
}

void hal_protocol_send_telemetry(void)
{
    chassis_telemetry_frame_t frame;

    // 从跨中断共享状态中做短临界区原子快照，避免与 5ms 运控产生字段撕裂
    uint32 primask = interrupt_global_disable();
    sys_state_t snap_state    = g_sys_status.state;
    uint8_t snap_last_cmd_seq = g_sys_status.last_cmd_seq;
    float snap_vbat           = g_sys_status.battery_voltag;
    uint8_t snap_estop        = g_sys_status.estop_latched;
    uint8_t snap_imu_fault    = g_sys_status.imu_fault;
    float snap_x              = motion_state.distance_x;
    float snap_y              = motion_state.distance_y;
    float snap_angle          = motion_state.current_angle;
    float snap_vx             = motion_state.current_vx;
    float snap_vy             = motion_state.current_vy;
    float snap_omega          = motion_state.current_omega;
    float snap_spd_l          = motion_state.wheel_spd_l;
    float snap_spd_r          = motion_state.wheel_spd_r;
    float snap_spd_b          = motion_state.wheel_spd_b;
    int32 snap_pwm_l          = motion_state.actual_pwm_l;
    int32 snap_pwm_r          = motion_state.actual_pwm_r;
    int32 snap_pwm_b          = motion_state.actual_pwm_b;
    interrupt_global_enable(primask);

    // 帧头与元数据
    frame.header[0]    = PROTOCOL_FRAME_HEADER_0;
    frame.header[1]    = PROTOCOL_FRAME_HEADER_1;
    frame.version      = PROTOCOL_VERSION;
    frame.node_id      = PROTOCOL_NODE_ID_CHASSIS;
    frame.msg_type     = PROTOCOL_MSG_TYPE_TELEMETRY;
    frame.seq_num      = s_tx_seq++;
    frame.payload_len  = sizeof(chassis_telemetry_payload_t);

    // 有效载荷填充
    frame.payload.uptime_ms    = hal_protocol_update_uptime_ms();
    frame.payload.sys_state    = (uint8_t)snap_state;
    frame.payload.last_cmd_seq = snap_last_cmd_seq;

    float mv_f = snap_vbat * 1000.0f;
    if (mv_f < 0.0f) mv_f = 0.0f;
    if (mv_f > 65535.0f) mv_f = 65535.0f;
    frame.payload.battery_mv   = (uint16_t)(mv_f + 0.5f);

    uint16_t err = 0u;
    if (snap_vbat < BATTERY_VOLTAG_MIN)
    {
        err |= PROTOCOL_ERR_BATTERY_LOW;
    }
    if (snap_imu_fault != 0u)
    {
        err |= PROTOCOL_ERR_IMU_FAULT;
    }
    if (snap_estop != 0u)
    {
        err |= PROTOCOL_ERR_ESTOP_ACTIVE;
    }
    frame.payload.error_flags  = err;

    frame.payload.cur_x        = hal_protocol_clamp_i16(snap_x);
    frame.payload.cur_y        = hal_protocol_clamp_i16(snap_y);
#if PROTOCOL_YAW_NORMALIZE_180
    frame.payload.cur_yaw      = hal_protocol_normalize_yaw_deci_deg(snap_angle);
#else
    frame.payload.cur_yaw      = hal_protocol_clamp_i16(snap_angle * 10.0f);
#endif
    frame.payload.cur_vx       = hal_protocol_clamp_i16(snap_vx);
    frame.payload.cur_vy       = hal_protocol_clamp_i16(snap_vy);
    frame.payload.cur_omega    = hal_protocol_clamp_i16(snap_omega * 100.0f);

    frame.payload.wheel_spd[0] = hal_protocol_clamp_i16(snap_spd_l);
    frame.payload.wheel_spd[1] = hal_protocol_clamp_i16(snap_spd_r);
    frame.payload.wheel_spd[2] = hal_protocol_clamp_i16(snap_spd_b);

    frame.payload.wheel_pwm[0] = hal_protocol_clamp_pwm(snap_pwm_l);
    frame.payload.wheel_pwm[1] = hal_protocol_clamp_pwm(snap_pwm_r);
    frame.payload.wheel_pwm[2] = hal_protocol_clamp_pwm(snap_pwm_b);

    frame.payload.reserved     = 0u;

    // 计算 CRC16：从 Version (Byte 2) 开始计算至 Payload 尾部 (Byte 42)，共 5 + 36 = 41 字节
    frame.crc16 = hal_protocol_crc16((const uint8_t *)&frame.version, 5u + sizeof(chassis_telemetry_payload_t));

    hal_protocol_tx_frame((const uint8_t *)&frame, sizeof(chassis_telemetry_frame_t), 0u);
}
