/* ADC 封装实现，使用 zf_driver_adc */
#include "hal_adc.h"

void hal_adc_init(void)
{
    adc_init(POWER_ADC_CHANNEL, ADC_12BIT);
}

float hal_adc_read_voltage_raw(void)
{
    return (adc_mean_filter_convert(POWER_ADC_CHANNEL, 10) * 3.3f * 10.16 / 4096.00f);
}
