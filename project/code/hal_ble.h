/* BLE6A20 简单封装 */
#ifndef _HAL_BLE_H_
#define _HAL_BLE_H_

#include "common_typedef.h"

extern fifo_struct ble6a20_fifo;
extern volatile uint8 hal_ble_rx_interrupt_flag;

void hal_ble_init(void);
bool hal_ble_send_string(const char *s);
bool hal_ble_send_buffer(const uint8 *buff, uint32 len);
void hal_ble_rx_callback(void);

#endif
