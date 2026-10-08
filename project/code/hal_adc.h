/* ADC 电压检测封装 */
#ifndef _HAL_ADC_H_
#define _HAL_ADC_H_

#include "common_typedef.h"

// ADC初始化，12bit(4096)
void hal_adc_init(void);

// 读取 ADC 10次滤波后的值
float hal_adc_read_voltage_raw(void);
#endif