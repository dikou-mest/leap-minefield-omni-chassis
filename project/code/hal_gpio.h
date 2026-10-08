/* GPIO ·â×°£ºLED / ·äÃùÆ÷ / °´¼ü */
#ifndef _HAL_GPIO_H_
#define _HAL_GPIO_H_

#include "common_typedef.h"

void hal_gpio_init(uint32 key_scan_tim);
void hal_led_set(uint8 id, uint8 on);
void hal_buzzer_set(uint8 on);

#endif
