/* BLE6A20 封装实现，使用 zf_device_ble6a20 提供的接口 */
#include "hal_ble.h"

fifo_struct ble6a20_fifo;
uint8 hal_ble_rx_interrupt_flag = 0;
void hal_ble_init(void)
{
    ble6a20_init();
}

bool hal_ble_send_string(const char* s)
{
    if (s)
    {
        ble6a20_send_string(s);
        return true;
    }
    return false;
}

bool hal_ble_send_buffer(const uint8* buff, uint32 len)
{
    if (buff && len)
    {
        ble6a20_send_buffer(buff, len); // 蓝牙转串口模块 发送数据块
        return true;
    }
    return false;
}

/**
 * @brief BLE接收回调函数
 *
 * 此函数用于处理BLE接收到的数据。当BLE模块接收到数据时，
 * 会调用此回调函数进行相应处理
 *
 * @return 无返回值
 * @note 此函数必须被外部中断函数调用，建议的调用路径:uart1_isr->ble6a20_callback->hal_ble_rx_callback
 */
void hal_ble_rx_callback(void)
{
    static uint32 ret = 0;
    static uint8 fifo_get_data[BLE_MAX_RX_LEN] = { 0 }, receive_flag = 0;
    uint32 fifo_data_count = fifo_used(&ble6a20_fifo); // 查看 fifo 是否存有数据
    uint8 data = 0;

    if (fifo_data_count == 0)
        return;

    for (uint32 i = 0; i < fifo_data_count; i++)
    {
        uint32 len = 1;
        if (fifo_read_buffer(&ble6a20_fifo, &data, &len, FIFO_READ_AND_CLEAN) != FIFO_SUCCESS || len == 0)
        {
            break;
        }

        if (data == '@')
        {
            // 发现帧头，重置参数开始新一帧数据的接收
            ret = 0;
            memset(fifo_get_data, 0, sizeof(fifo_get_data));
            receive_flag = 1; // 接收标志位置位
        }

        if (receive_flag)
        {
            if (ret < BLE_MAX_RX_LEN)
            {
                fifo_get_data[ret] = data;
                ret++;

                // 检查帧尾
                if (data == '!')
                {
                    // 检查数据长度是否符合预期格式 (@XXXXYYYY! 共10字节)
                    if (ret == 10 && fifo_get_data[0] == '@' && fifo_get_data[9] == '!')
                    {
                        // 验证数据是否都是数字字符
                        bool is_valid = true;
                        for (int j = 1; j <= 8; j++) {
                            if (fifo_get_data[j] < '0' || fifo_get_data[j] > '9') {
                                is_valid = false;
                                break;
                            }
                        }

                        if (is_valid)
                        {
                            if (fifo_get_data[1] == '1')
                                motion_state.target_x = -1 * (float)((fifo_get_data[2] - '0') * 100 + (fifo_get_data[3] - '0') * 10 + (fifo_get_data[4] - '0'));
                            else if (fifo_get_data[1] == '0')
                                motion_state.target_x = 1 * (float)((fifo_get_data[2] - '0') * 100 + (fifo_get_data[3] - '0') * 10 + (fifo_get_data[4] - '0'));
                            if (fifo_get_data[5] == '1')
                                motion_state.target_y = -1 * (float)((fifo_get_data[6] - '0') * 100 + (fifo_get_data[7] - '0') * 10 + (fifo_get_data[8] - '0'));
                            else if (fifo_get_data[5] == '0')
                                motion_state.target_y = (float)((fifo_get_data[6] - '0') * 100 + (fifo_get_data[7] - '0') * 10 + (fifo_get_data[8] - '0'));

                            // 打印接收到的数据
                            printf("Received data from BLE: target_x = %.2f, target_y = %.2f\r\n",
                                motion_state.target_x, motion_state.target_y);
                        }
                        else {
                            // 如果数据不合法，清空缓冲区重新开始
                            ret = 0;
                            fifo_clear(&ble6a20_fifo);
                            memset(fifo_get_data, 0, sizeof(fifo_get_data));
                            receive_flag = 0;
                        }
                    }
                    else
                    {
                        // 如果帧格式不对，清空缓冲区重新开始
                        ret = 0;
                        fifo_clear(&ble6a20_fifo);
                        memset(fifo_get_data, 0, sizeof(fifo_get_data));
                        receive_flag = 0;
                    }
                }
            }
            else {
                // 缓冲区溢出，重置所有参数
                ret = 0;
                fifo_clear(&ble6a20_fifo); // 清空 fifo 缓冲
                memset(fifo_get_data, 0, sizeof(fifo_get_data));
                receive_flag = 0; // 清除接收标志位
            }
        }
    }
    hal_ble_rx_interrupt_flag = 1;
}