// filepath: hal_can.c
// CAN 分量逻辑层实现 - CAN 通信抽象实现
/*
临时记录:
TXBC=0x00082098
*/

#include "hal_can.h"

// ================================ CAN 接收缓冲区 ================================
#define CAN_RX_BUFFER_SIZE      32
#define CAN_RX_STREAM_FIFO_SIZE 512

static can_frame_t can_rx_buffer[CAN_RX_BUFFER_SIZE];
static volatile uint16_t can_rx_head = 0;    // 写指针
static volatile uint16_t can_rx_tail = 0;    // 读指针
static volatile uint32_t can_error_flag = 0; // 错误标志

static uint8 can_rx_stream_buf[CAN_RX_STREAM_FIFO_SIZE];
static fifo_struct can_rx_stream_fifo;

void can0_ch1_isr(void);                    // CAN0 接收中断服务函数声明
void (*can_isr_func[1])() = { can0_ch1_isr }; // 定义函数指针，用于注册接收回调

// ================ CAN 固定过滤器 (只接收下发给底盘的 0x100) =================
// 使用 Rx FIFO 0 承接分片突发包，避免单槽 Dedicated Rx Buffer 溢出丢片
static const cy_stc_id_filter_t hal_can_std_filters[] =
{
    CANFD_CONFIG_STD_ID_FILTER_CLASSIC(CAN_MSG_ID_MOTION_CMD, 0x7FFu, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0),
};

// 前向声明: 驱动回调
static void hal_canfd_rx_callback(bool bRxFifoMsg, uint8_t u8MsgBufOrRxFifoNum, cy_stc_canfd_msg_t* pstcCanFDmsg);

// 临时测试函数
void debug_printf(void)
{
    // debug
    printf("\n=== Final Config Check ===\n");
    printf("CCCR =0x%08lx (INIT=%lu, CCE=%lu)\n",
        CAN_PORT->M_TTCAN.unCCCR.u32Register,
        CAN_PORT->M_TTCAN.unCCCR.stcField.u1INIT,
        CAN_PORT->M_TTCAN.unCCCR.stcField.u1CCE);
    printf("NBTP =0x%08lx (Prescaler=%lu, TSEG1=%lu, TSEG2=%lu)\n",
        CAN_PORT->M_TTCAN.unNBTP.u32Register,
        ((CAN_PORT->M_TTCAN.unNBTP.u32Register >> 16) & 0x7F),
        ((CAN_PORT->M_TTCAN.unNBTP.u32Register >> 8) & 0xFF),
        (CAN_PORT->M_TTCAN.unNBTP.u32Register & 0x7F));
    printf("TXBC =0x%08lx (NDTB=%lu, TBSA=0x%lX)\n",
        CAN_PORT->M_TTCAN.unTXBC.u32Register,
        (CAN_PORT->M_TTCAN.unTXBC.u32Register >> 16) & 0x3F,
        (CAN_PORT->M_TTCAN.unTXBC.u32Register >> 2) & 0x3FFF);
    printf("TXESC=0x%08lx (TBDS=%lu -> %u bytes)\n",
        CAN_PORT->M_TTCAN.unTXESC.u32Register,
        (CAN_PORT->M_TTCAN.unTXESC.u32Register >> 16) & 0x07,
        (1 << (((CAN_PORT->M_TTCAN.unTXESC.u32Register >> 16) & 0x07) + 3)));
    printf("RXBC =0x%08lx (RBSA=0x%lX)\n",
        CAN_PORT->M_TTCAN.unRXBC.u32Register,
        (CAN_PORT->M_TTCAN.unRXBC.u32Register >> 2) & 0x3FFF);
    printf("RXESC=0x%08lx (RBDS=%lu -> %u bytes)\n",
        CAN_PORT->M_TTCAN.unRXESC.u32Register,
        CAN_PORT->M_TTCAN.unRXESC.u32Register & 0x07,
        (1 << ((CAN_PORT->M_TTCAN.unRXESC.u32Register & 0x07) + 3)));
    printf("RXF0C=0x%08lx (F0S=%lu, F0SA=0x%lX) - FIFO0 %s\n",
        CAN_PORT->M_TTCAN.unRXF0C.u32Register,
        (CAN_PORT->M_TTCAN.unRXF0C.u32Register >> 16) & 0x7F,
        (CAN_PORT->M_TTCAN.unRXF0C.u32Register >> 2) & 0x3FFF,
        ((CAN_PORT->M_TTCAN.unRXF0C.u32Register >> 16) & 0x7F) == 0 ? "DISABLED" : "ENABLED");
    printf("SIDFC=0x%08lx (LSS=%lu, FLSSA=0x%lX)\n",
        CAN_PORT->M_TTCAN.unSIDFC.u32Register,
        (CAN_PORT->M_TTCAN.unSIDFC.u32Register >> 16) & 0xFF,
        (CAN_PORT->M_TTCAN.unSIDFC.u32Register >> 2) & 0x3FFF);
    printf("GFC  =0x%08lx (ANFS=%lu, ANFE=%lu)\n",
        CAN_PORT->M_TTCAN.unGFC.u32Register,
        CAN_PORT->M_TTCAN.unGFC.u32Register & 0x03,
        (CAN_PORT->M_TTCAN.unGFC.u32Register >> 2) & 0x03);
    printf("IE   =0x%08lx (DRXE=%lu)\n",
        CAN_PORT->M_TTCAN.unIE.u32Register,
        CAN_PORT->M_TTCAN.unIE.u32Register & 0x80000000);
    printf("=========================\n\n");

    // 验证配置
    printf("=== Final Config Check ===\n");
    printf("CCCR=0x%08lx\n", CAN_PORT->M_TTCAN.unCCCR.u32Register);
    printf("NBTP=0x%08lx\n", CAN_PORT->M_TTCAN.unNBTP.u32Register);
    printf("TXBC=0x%08lx\n", CAN_PORT->M_TTCAN.unTXBC.u32Register);
    printf("TXESC=0x%08lx (TBDS=%lu)\n",
        CAN_PORT->M_TTCAN.unTXESC.u32Register,
        (CAN_PORT->M_TTCAN.unTXESC.u32Register >> 16) & 0x07);
    printf("RXESC=0x%08lx\n", CAN_PORT->M_TTCAN.unRXESC.u32Register);
    printf("=========================\n");
}

/**
 * @brief 初始化硬件抽象层CAN控制器
 *
 * 配置CAN外设的寄存器参数，canGPIO引脚，包括波特率设置、过滤器配置和中断使能。
 * 该函数会执行硬件自检并进入正常工作模式。
 *
 * @return int32_t 状态返回值
 *         = 0  : 初始化成功
 *         < 0  : 错误码（具体见hal_can_err.h定义）
 *                - CAN_ERR_HW_FAILURE  硬件自检失败
 *                - CAN_ERR_CONFIG      参数配置错误
 */
int32_t hal_can_init(void)
{
    // ====================== CAN GPIO引脚 使能 ======================
    cy_stc_gpio_pin_config_t CAN_TX_PIN_CONFIG =
    {
        .outVal = 1,
        .driveMode = CY_GPIO_DM_STRONG_IN_OFF,
        .hsiom = CAN_TX_HSIOM,
        .intEdge = CY_GPIO_INTR_DISABLE,
        .vtrip = CY_GPIO_VTRIP_CMOS,
        .slewRate = CY_GPIO_SLEW_FAST,
        .driveSel = CY_GPIO_DRIVE_FULL,
        .vregEn = 0,
        .ibufMode = 0,
    };

    cy_stc_gpio_pin_config_t CAN_RX_PIN_CONFIG =
    {
        .outVal = 0,
        .driveMode = CY_GPIO_DM_HIGHZ,
        .hsiom = CAN_RX_HSIOM,
        .intEdge = CY_GPIO_INTR_DISABLE,
        .vtrip = CY_GPIO_VTRIP_CMOS,
        .slewRate = CY_GPIO_SLEW_FAST,
        .driveSel = CY_GPIO_DRIVE_FULL,
        .vregEn = 0,
        .ibufMode = 1,
    };

    Cy_GPIO_Pin_Init(GPIO_PRT0, CAN_TX_PIN, &CAN_TX_PIN_CONFIG);
    Cy_GPIO_Pin_Init(GPIO_PRT0, CAN_RX_PIN, &CAN_RX_PIN_CONFIG);
    // ====================== CAN GPIO引脚 使能 ======================

    // ====================== CAN FD 时钟使能 ======================
    Cy_SysClk_PeriphAssignDivider(PCLK_CANFD0_CLOCK_CAN1, CY_SYSCLK_DIV_8_BIT, 0u);
    Cy_SysClk_PeriphSetDivider(Cy_SysClk_GetClockGroup(PCLK_CANFD0_CLOCK_CAN1), CY_SYSCLK_DIV_8_BIT, 0u, 9u);
    Cy_SysClk_PeriphEnableDivider(Cy_SysClk_GetClockGroup(PCLK_CANFD0_CLOCK_CAN1), CY_SYSCLK_DIV_8_BIT, 0u);

    Cy_CANFD_ClockInit(CAN_PORT, 0u, CY_CANFD_CLOCK_SOURCE_MAIN);
    if (CAN_DEBUG)
        printf("CAN Port Address: 0x%08lx\n", (uint32_t)CAN_PORT);

    // ====================== CAN FD 时钟使能 ======================

    // 使用 SDK 的配置结构体
    cy_stc_canfd_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    // Callback 配置
    cfg.txCallback = NULL;
    cfg.rxCallback = hal_canfd_rx_callback;
    cfg.rxFifoWithTopCallback = NULL;
    cfg.statusCallback = NULL;
    cfg.errorCallback = NULL;

    // 基本模式配置
    cfg.canFDMode = false; // 经典 CAN 模式

    // 波特率配置 (500kbps)
    // PCLK_CAN = 8MHz (80MHz / 10 分频)
    // 目标：500kbps = 8MHz / (prescaler × TQ_total)
    // TQ_total = 1(SYNC_SEG) + 13(TSEG1) + 2(TSEG2) = 16
    // prescaler = 8,000,000 / (500,000 × 16) = 1
    cfg.bitrate.prescaler = 1u;     // 预分频
    cfg.bitrate.timeSegment1 = 13u; // TSEG1
    cfg.bitrate.timeSegment2 = 2u;  // TSEG2
    cfg.bitrate.syncJumpWidth = 1u; // SJW

    // 初始化软件接收字节流 FIFO (先于 CAN 中断使能)
    can_rx_head = 0;
    can_rx_tail = 0;
    can_error_flag = 0;
    fifo_init(&can_rx_stream_fifo, FIFO_DATA_8BIT, can_rx_stream_buf, CAN_RX_STREAM_FIFO_SIZE);

    // Tx/Rx 缓冲区配置
    cfg.noOfTxBuffers = 8u; // 8 个发送缓冲区(按 0->7 升序仲裁，保证分片严格保序)
    cfg.noOfRxBuffers = 4u; // 保留 4 个 Dedicated Rx 槽位
    cfg.txBufferDataSize = CY_CANFD_BUFFER_DATA_SIZE_8;
    cfg.rxBufferDataSize = CY_CANFD_BUFFER_DATA_SIZE_8;

    // 开启 Rx FIFO 0 (16 槽位阻塞模式) 防止主机分片突发覆盖
    cfg.rxFifo0DataSize = CY_CANFD_BUFFER_DATA_SIZE_8;
    cfg.rxFifo0Config.mode = CY_CANFD_FIFO_MODE_BLOCKING;
    cfg.rxFifo0Config.watermark = 0u;
    cfg.rxFifo0Config.numberOfFifoElements = 16u;
    cfg.rxFifo0Config.topPointerLogicEnabled = false;

    cfg.rxFifo1DataSize = CY_CANFD_BUFFER_DATA_SIZE_8;
    cfg.rxFifo1Config.mode = CY_CANFD_FIFO_MODE_BLOCKING;
    cfg.rxFifo1Config.watermark = 0u;
    cfg.rxFifo1Config.numberOfFifoElements = 0u;
    cfg.rxFifo1Config.topPointerLogicEnabled = false;

    // -------------------- 过滤器配置 --------------------
    cfg.sidFilterConfig.numberOfSIDFilters = sizeof(hal_can_std_filters) / sizeof(hal_can_std_filters[0]); // 过滤器数量为2
    cfg.sidFilterConfig.sidFilter = hal_can_std_filters;                                                   // 用到的两个过滤器

    cfg.extidFilterConfig.numberOfEXTIDFilters = 0; //  无扩展帧(使用标准can，发送帧为标准帧(11位id))
    cfg.extidFilterConfig.extidFilter = NULL;       // 无扩展帧相关过滤器配置

    // 全局过滤器: 拒收不匹配的帧（只接收上面配置的 ID）
    cfg.globalFilterConfig.nonMatchingFramesStandard = CY_CANFD_REJECT_NON_MATCHING;
    cfg.globalFilterConfig.nonMatchingFramesExtended = CY_CANFD_REJECT_NON_MATCHING;

    // 调用 SDK 初始化函数（这会自动配置 Message RAM）
    cy_en_canfd_status_t init_status = Cy_CANFD_Init(CAN_PORT, &cfg);
    if (CAN_DEBUG)
        printf("Cy_CANFD_Init status: %d\n", init_status);

    // 等待初始化完成
    system_delay_ms(10);

    // 中断配置
    cy_stc_sysint_irq_t can_irq_cfg;
    can_irq_cfg.sysIntSrc = CAN_IRQN;
    can_irq_cfg.intIdx = CAN_USE_ISR;
    can_irq_cfg.isEnabled = true;
    interrupt_init(&can_irq_cfg, can0_ch1_isr, 1);
    if (CAN_DEBUG)
        debug_printf();

    return 0;
}

static uint8_t hal_can_find_tx_start_slot(uint32_t needed_frames)
{
    // Bosch M_TTCAN 对同 ID Dedicated TX Buffers 按索引 0->7 升序仲裁发送:
    // 必须排在当前最高 pending 槽位之后，避免跨 7->0 回绕导致分片乱序。
    int32_t highest_pending = -1;
    for (uint8_t idx = 0u; idx < 8u; idx++)
    {
        cy_en_canfd_tx_buffer_status_t st = Cy_CANFD_GetTxBufferStatus(CAN_PORT, idx);
        if (st == CY_CANFD_TX_BUFFER_PENDING || st == CY_CANFD_TX_BUFFER_CANCEL_REQUESTED)
        {
            highest_pending = (int32_t)idx;
        }
    }

    uint32_t start_buf = (uint32_t)(highest_pending + 1);
    if (start_buf + needed_frames > 8u)
    {
        return 0xFFu;
    }
    return (uint8_t)start_buf;
}

// ================================ CAN 发送 ================================
int32_t hal_can_send(can_frame_t* frame)
{
    cy_en_canfd_status_t status;
    cy_stc_canfd_msg_t txMsg;

    if (frame == NULL || frame->id > 0x7FFu || frame->dlc > 8u)
    {
        return -1;
    }

    memset(&txMsg, 0, sizeof(txMsg));
    txMsg.canFDFormat = false;
    txMsg.idConfig.extended = false;
    txMsg.idConfig.identifier = frame->id;
    txMsg.dataConfig.dataLengthCode = frame->dlc;
    memcpy((uint8_t*)txMsg.dataConfig.data, frame->data, frame->dlc);

    uint32 primask = interrupt_global_disable();
    uint8_t slot = hal_can_find_tx_start_slot(1u);
    if (slot == 0xFFu)
    {
        interrupt_global_enable(primask);
        return -1;
    }

    status = Cy_CANFD_UpdateAndTransmitMsgBuffer(CAN_PORT, slot, &txMsg);
    interrupt_global_enable(primask);

    return (status == CY_CANFD_SUCCESS) ? 0 : -1;
}

int32_t hal_can_send_stream(uint32_t id, const uint8_t *data, uint32_t len)
{
    if (data == NULL || len == 0u || id > 0x7FFu)
    {
        return -1;
    }

    uint32_t needed_frames = (len + 7u) / 8u;
    if (needed_frames > 8u)
    {
        return -1;
    }

    uint32 primask = interrupt_global_disable();
    uint8_t start_slot = hal_can_find_tx_start_slot(needed_frames);
    if (start_slot == 0xFFu)
    {
        interrupt_global_enable(primask);
        return -1;
    }

    cy_stc_canfd_msg_t txMsg;
    for (uint32_t f = 0u; f < needed_frames; f++)
    {
        uint32_t offset = f * 8u;
        uint32_t remain = len - offset;
        uint8_t dlc = (uint8_t)((remain > 8u) ? 8u : remain);

        memset(&txMsg, 0, sizeof(txMsg));
        txMsg.canFDFormat = false;
        txMsg.idConfig.extended = false;
        txMsg.idConfig.identifier = id;
        txMsg.dataConfig.dataLengthCode = dlc;
        memcpy((uint8_t *)txMsg.dataConfig.data, data + offset, dlc);

        if (Cy_CANFD_UpdateAndTransmitMsgBuffer(CAN_PORT, (uint8_t)(start_slot + f), &txMsg) != CY_CANFD_SUCCESS)
        {
            interrupt_global_enable(primask);
            return -1;
        }
    }

    interrupt_global_enable(primask);
    return 0;
}

uint32_t hal_can_read_stream(uint8_t *out_buf, uint32_t max_len)
{
    if (out_buf == NULL || max_len == 0u)
    {
        return 0u;
    }

    uint32 primask = interrupt_global_disable();
    uint32 read_len = fifo_used(&can_rx_stream_fifo);
    if (read_len > max_len)
    {
        read_len = max_len;
    }
    if (read_len > 0u)
    {
        fifo_read_buffer(&can_rx_stream_fifo, out_buf, &read_len, FIFO_READ_AND_CLEAN);
    }
    interrupt_global_enable(primask);

    return read_len;
}

// ================================ CAN 接收数据 ================================
int32_t hal_can_receive(can_frame_t* frame)
{
    if (frame == NULL)
    {
        return -1;
    }

    // 检查缓冲区是否有数据
    if (can_rx_head == can_rx_tail)
    {
        return 0; // 无新数据
    }

    // 复制数据
    memcpy(frame, &can_rx_buffer[can_rx_tail], sizeof(can_frame_t));

    // 更新读指针，每个指针是一帧can数据(包括id,dlc,data)
    can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUFFER_SIZE;


    // ========================================================================
#if !PROTOCOL_CAN_BINARY_EN
    if (frame->id == CAN_MSG_ID_MOTION_CMD && frame->dlc == CAN_BYTWIDTH) // 八字节且id相同
    {
        // printf("%s\r\n", can_frame.data); // debug
        if ((frame->data[0] == '0' || frame->data[0] == '1') && (frame->data[4] == '0' || frame->data[4] == '1')) // 包头包尾确定
        {
            float temp_x = 0, temp_y = 0;
            if (frame->data[0] == '0')
                temp_x = (float)((frame->data[1] - '0') * 100 + (frame->data[2] - '0') * 10 + (frame->data[3] - '0'));
            else if (frame->data[0] == '1')
                temp_x = -(float)((frame->data[1] - '0') * 100 + (frame->data[2] - '0') * 10 + (frame->data[3] - '0'));
            if (frame->data[4] == '0')
                temp_y = (float)((frame->data[5] - '0') * 100 + (frame->data[6] - '0') * 10 + (frame->data[7] - '0'));
            else if (frame->data[4] == '1')
                temp_y = -(float)((frame->data[5] - '0') * 100 + (frame->data[6] - '0') * 10 + (frame->data[7] - '0'));
            if (temp_x == 999 && temp_y == 999) // 特例: 999表示无效数据
                return 0;
            motion_state.temp_x = temp_y;
            motion_state.temp_y = temp_x;
            motion_state.can_receive = 1;
            return 1;
        }
    }
#endif
    return 0; // 数据无效
    // ========================================================================
}

// ================================ CAN 接收运动控制命令(轮询模式) ================================

/**
 * @brief 接收并解析 CAN 总线运动控制命令
 *
 * 该函数从 CAN 总线接收数据帧，验证数据格式并解析运动控制参数。
 * 有效的命令帧需要满足以下条件：
 * - CAN ID 匹配运动命令 ID (CAN_MSG_ID_MOTION_CMD)
 * - 数据长度为 CAN_BYTWIDTH 字节
 *
 * @return uint8 解析结果：1-成功接收并解析有效命令；0-接收失败或数据无效
 */
uint8 hal_can_receive_motion_cmd(void)
{
    can_frame_t can_frame = { 0 };
    uint8 ret = hal_can_receive(&can_frame);
    if (ret)
    {
        if (can_frame.id == CAN_MSG_ID_MOTION_CMD && can_frame.dlc == CAN_BYTWIDTH) // 八字节且id相同
        {
            // printf("%s\r\n", can_frame.data); // debug
            if ((can_frame.data[0] == '0' || can_frame.data[0] == '1') && (can_frame.data[4] == '0' || can_frame.data[4] == '1')) // 包头包尾确定
            {
                if (can_frame.data[0] == '0')
                    motion_state.target_x = (float)((can_frame.data[1] - '0') * 100 + (can_frame.data[2] - '0') * 10 + (can_frame.data[3] - '0'));
                else if (can_frame.data[0] == '1')
                    motion_state.target_x = -(float)((can_frame.data[1] - '0') * 100 + (can_frame.data[2] - '0') * 10 + (can_frame.data[3] - '0'));
                if (can_frame.data[4] == '0')
                    motion_state.target_y = (float)((can_frame.data[5] - '0') * 100 + (can_frame.data[6] - '0') * 10 + (can_frame.data[7] - '0'));
                else if (can_frame.data[4] == '1')
                    motion_state.target_y = -(float)((can_frame.data[5] - '0') * 100 + (can_frame.data[6] - '0') * 10 + (can_frame.data[7] - '0'));
                return 1;
            }
        }
    }
    return 0;
}

// ================================ CAN 错误处理 ================================
uint32_t hal_can_get_error(void)
{
    uint32_t err = can_error_flag;
    can_error_flag = 0; // 清除错误标志
    return err;
}

// ================================ CAN 清除缓冲区 ================================
void hal_can_clear_rx_buffer(void)
{
    uint32 primask = interrupt_global_disable();
    can_rx_head = 0;
    can_rx_tail = 0;
    fifo_clear(&can_rx_stream_fifo);
    interrupt_global_enable(primask);
}

// ================================ CAN 驱动回调 (内部实现) ================================
/*
 * @brief CAN 硬件产生中断 →
 * can0_ch1_isr 被调用 →
 * Cy_CANFD_IrqHandler 处理中断 →
 * 如果收到消息，会调用 cfg.rxCallback 指向的函数
 *
 * 该函数在接收到 CAN FD 消息时被调用，负责将接收到的数据帧提取并存储到
 * 环形缓冲区中供上层应用处理。如果缓冲区满，则丢弃最旧的数据并设置错误标志。
 *
 * @param bRxFifoMsg 指示是否为 RX FIFO 消息的标志
 *                   - true: 消息来自 RX FIFO
 *                   - false: 消息来自消息缓冲区
 * @param u8MsgBufOrRxFifoNum 消息缓冲区或 RX FIFO 的编号，用于标识消息来源
 * @param pstcCanFDmsg 指向 CAN FD 消息结构的指针，包含完整的接收消息数据
 *                     包括标识符、数据长度码和数据字节
 *
 * @note 此函数可能在中断上下文中执行，应避免使用阻塞操作
 * @note 环形缓冲区大小为 CAN_RX_BUFFER_SIZE，采用先进先出策略
 */
static void hal_canfd_rx_callback(bool bRxFifoMsg, uint8_t u8MsgBufOrRxFifoNum, cy_stc_canfd_msg_t* pstcCanFDmsg)
{
    (void)bRxFifoMsg;
    (void)u8MsgBufOrRxFifoNum;
    if (pstcCanFDmsg == NULL)
        return;

    uint32_t rx_id = pstcCanFDmsg->idConfig.identifier;
    uint8_t rx_dlc = (uint8_t)pstcCanFDmsg->dataConfig.dataLengthCode;
    if (rx_dlc > 8u)
        rx_dlc = 8u;

#if PROTOCOL_CAN_BINARY_EN
    if (rx_id == CAN_MSG_ID_MOTION_CMD && rx_dlc > 0u)
    {
        if (fifo_write_buffer(&can_rx_stream_fifo, (void *)pstcCanFDmsg->dataConfig.data, rx_dlc) != FIFO_SUCCESS)
        {
            can_error_flag |= 0x01u;
        }
    }
#else
    can_frame_t frame;
    frame.id = rx_id;
    frame.dlc = rx_dlc;
    memcpy(frame.data, (uint8_t*)pstcCanFDmsg->dataConfig.data, frame.dlc);

    // 将收到的数据写入环形缓冲区（ISR 上下文）
    can_rx_buffer[can_rx_head] = frame;
    can_rx_head = (can_rx_head + 1) % CAN_RX_BUFFER_SIZE;

    if (can_rx_head == can_rx_tail)
    {
        // 缓冲区溢出 -> 丢弃最旧数据并标记错误
        can_error_flag |= 0x01;
        can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUFFER_SIZE;
    }
#endif
}

uint32_t Check_CLK_HF2(void) // 测量HFCLK2频率的函数，单位Hz，can总线频率一般即为HFCLK2的频率
{
    cy_stc_base_clk_freq_t freqInfo =
    {
        .clk_imo_freq = CY_CLK_IMO_FREQ_HZ,
        .clk_ext_freq = CY_CLK_EXT_FREQ_HZ,
        .clk_eco_freq = CY_CLK_ECO_FREQ_HZ,
        .clk_ilo0_freq = CY_CLK_HVILO0_FREQ_HZ,
        .clk_ilo1_freq = CY_CLK_HVILO1_FREQ_HZ,
        .clk_wco_freq = CY_CLK_WCO_FREQ_HZ,
    };

    // cy_en_sysclk_status_t retVal;
    // retVal = Cy_SysClk_InitGetFreqParams(&freqInfo);
    Cy_SysClk_InitGetFreqParams(&freqInfo);
    uint32_t freq;
    Cy_SysClk_GetHfClkFrequency(CY_SYSCLK_HFCLK_2, &freq); // 单位 Hz
    return freq;
}

// ================================ CAN 轮询接收 ===============================
/**
 * @brief 轮询方式检查并读取 CAN 消息
 *
 * 工作原理：
 * 1. 检查 NDAT1 寄存器，查看哪些 Rx Buffer 有新数据
 * 2. 如果有数据，从对应的 Buffer 读取消息
 * 3. 清除 NDAT 标志
 *
 * @param frame 指向存储接收帧的缓冲区
 * @return int32_t
 *         1 : 成功接收到数据
 *         0 : 没有新数据
 *         -1: 错误
 */
int32_t hal_can_poll_receive(can_frame_t* frame)
{
    uint32 ndat1;
    uint8 buffer_idx = 0;

    if (frame == NULL)
    {
        return -1;
    }

    // 检查 NDAT1 寄存器（Bit 0-31 对应 Rx Buffer 0-31）
    ndat1 = CAN_PORT->M_TTCAN.unNDAT1.u32Register;

    if (ndat1 == 0)
    {
        // 没有新数据
        return 0;
    }

    // 找到第一个有数据的 Buffer
    for (buffer_idx = 0; buffer_idx < 32; buffer_idx++)
    {
        if ((ndat1 & (1ul << buffer_idx)) != 0)
        {
            break;
        }
    }

    if (buffer_idx >= 32)
    {
        return 0; // 不应该到这里
    }
    if (CAN_DEBUG)
        printf("[POLL] Data in Buffer %u (NDAT1=0x%08lX)\n", buffer_idx, ndat1);

    // 计算 Rx Buffer 地址
    uint32_t* rx_buf_addr = Cy_CANFD_CalcRxBufAdrs(CAN_PORT, buffer_idx);

    if (rx_buf_addr == NULL)
    {
        if (CAN_DEBUG)
            printf("[ERROR] Invalid Rx Buffer address\n");
        return -1;
    }
    if (CAN_DEBUG)
        printf("[POLL] Rx Buffer Address: 0x%08lX\n", (uint32_t)rx_buf_addr);

    cy_stc_canfd_msg_t canfd_msg;
    Cy_CANFD_ExtractMsgFromRXBuffer((cy_stc_canfd_rx_buffer_t*)rx_buf_addr, &canfd_msg);

    // 转换为我们需要的 can_frame_t 格式
    frame->id = canfd_msg.idConfig.identifier;
    frame->dlc = canfd_msg.dataConfig.dataLengthCode;
    if (frame->dlc > 8)
    {
        frame->dlc = 8;
    }

    // 复制数据
    for (uint8 i = 0; i < frame->dlc; i++)
    {
        frame->data[i] = ((uint8_t*)canfd_msg.dataConfig.data)[i];
    }
    if (CAN_DEBUG)
        printf("[?RX] ID=0x%03X, DLC=%u, Data:", frame->id, frame->dlc);
    for (uint8 i = 0; i < frame->dlc; i++)
    {
        if (CAN_DEBUG)
            printf("%02X ", frame->data[i]);
    }
    if (CAN_DEBUG)
        printf("\n");

    // 清除 NDAT 标志（写 1 清除）
    CAN_PORT->M_TTCAN.unNDAT1.u32Register = (1ul << buffer_idx);

    return 1;
}

// ================================ CAN 中断回调 (用户补充) ================================
// 模板代码如下: (保留，以便用户参考如何在没有 PDL 回调时读取消息)
//
// void CAN_Channel0_IRQHandler(void)
// {
//     can_frame_t frame;
//     uint32_t msg_id;
//     uint8_t msg_len;
//     uint8_t msg_data[8];
//
//     // 调用 SDK 函数读取 CAN 消息
//     // cy_canfd_receive(CAN_CHANNEL_0, &msg_id, msg_data, &msg_len);
//
//     if(...收到新消息...) {
//         frame.id = msg_id;
//         frame.dlc = msg_len;
//         memcpy(frame.data, msg_data, msg_len);
//
//         // 存储到缓冲区
//         can_rx_buffer[can_rx_head] = frame;
//         can_rx_head = (can_rx_head + 1) % CAN_RX_BUFFER_SIZE;
//
//         if (can_rx_head == can_rx_tail) {
//             can_error_flag |= 0x01;  // 缓冲区溢出错误
//             can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUFFER_SIZE;
//         }
//     }
// }
