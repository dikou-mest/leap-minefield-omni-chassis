/* BLE6A20 封装实现，使用 zf_device_ble6a20 提供的接口 */
#include "hal_ble.h"

fifo_struct ble6a20_fifo;
uint8 hal_ble_rx_interrupt_flag = 0;
void hal_ble_init(void)
{
    ble6a20_init();
}

bool hal_ble_send_string(const char *s)
{
    if (s)
    {
        ble6a20_send_string(s);
        return true;
    }
    return false;
}

bool hal_ble_send_buffer(const uint8 *buff, uint32 len)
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
 * 该函数用于处理BLE接收到的数据。当BLE模块接收到数据时，
 * 会调用此回调函数进行相应的处理。
 *
 * @return 无返回值
 * @note 该函数无需主动调用，只需hal_ble_init后即默认使用接收中断，蓝牙接收中断调用过程:uart1_isr->ble6a20_callback->hal_ble_rx_callback
 */
void hal_ble_rx_callback(void)
{
    static uint32 ret = 0;
    static uint8 fifo_get_data[BLE_MAX_RX_LEN] = {0};
    uint32 fifo_data_count = fifo_used(&ble6a20_fifo); // 查看 fifo 是否有数据,fifo_data_count一般为1
    uint8 data = 0;

    fifo_read_buffer(&ble6a20_fifo, &data, &fifo_data_count, FIFO_READ_AND_CLEAN); // 将 fifo 中数据读出并清空 fifo 挂载的缓冲
    fifo_get_data[ret] = data;                                                     // 赋值
    ret++;                                                                         // fifo_get_data数组索引++
    if (data == '@' && fifo_data_count != 0)                                       // 读取到数据了,且标志位为@,即为接收到一帧数据
    {
        fifo_get_data[ret - 1] = '\0';
        /* ——————————————————————————在以下处理数据—————————————————————————— */
        //  利用fifo_get_data处理接收到的数据
        // for (uint8 i = 0; i < ret - 1; i++) // 丢去标志@
        // {
        //     printf("%c", fifo_get_data[i]);
        // }
        if (fifo_get_data[0] == 'p' && fifo_get_data[1] == 'i' && fifo_get_data[2] == 'd')
        {
            char kp_str[5] = {0}, ki_str[5] = {0}, kd_str[5] = {0};
            for (uint8 i = 0; i < 4; i++)
            {
                kp_str[i] = (char)fifo_get_data[i + 3];
                ki_str[i] = (char)fifo_get_data[i + 8];
                kd_str[i] = (char)fifo_get_data[i + 13];
            }
            float kp = func_str_to_float(kp_str);
            float ki = func_str_to_float(ki_str);
            float kd = func_str_to_float(kd_str);
            pid_set_params(&angle_pid, kp, ki, kd);
            // printf("kp:%f ki:%f kd:%f\r\n", speed_pid.kp, speed_pid.ki, speed_pid.kd);
        }
        if (fifo_get_data[0] == 's' && fifo_get_data[1] == 'p' && fifo_get_data[2] == 'd')
        {
            char spd_str[6] = {0};
            for (uint8 i = 0; i < 5; i++)
            {
                spd_str[i] = (char)fifo_get_data[i + 3];
            }
            int32 speed = func_str_to_int(spd_str);
            motion_state.wheel_tar_b = speed;
            // printf("%.2f\r\n", motion_state.wheel_tar_b);
        }
        ret = 0;                                         // 索引复位,准备接收下一帧数据
        memset(fifo_get_data, 0, sizeof(fifo_get_data)); // 清空数据缓存
        return;
    }
    //  利用fifo_get_data处理接收到的数据
}
