/* GPIO 封装实现 */
#include "hal_gpio.h"

void hal_gpio_init(uint32 key_scan_tim)
{
    gpio_init(LED1_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(LED2_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(LED3_PIN, GPO, 0, GPO_PUSH_PULL);

    gpio_init(BUZZER_PIN, GPO, 1, GPO_PUSH_PULL);

    // gpio_init(KEY1_PIN, GPI, 1, GPI_FLOATING_IN);
    // gpio_init(KEY2_PIN, GPI, 1, GPI_FLOATING_IN);
    // gpio_init(KEY3_PIN, GPI, 1, GPI_FLOATING_IN);
    // gpio_init(KEY4_PIN, GPI, 1, GPI_FLOATING_IN);
    key_init(key_scan_tim); //按键扫描周期(单位ms)
}

void hal_led_set(uint8 id, uint8 on)
{
    if (id == 0)
        gpio_set_level(LED1_PIN, on);
    else if (id == 1)
        gpio_set_level(LED2_PIN, on);
    else if (id == 2)
        gpio_set_level(LED3_PIN, on);
}

void hal_buzzer_set(uint8 on)
{
    gpio_set_level(BUZZER_PIN, on);
}

// 按键相关见zf_device_key.c/.h
