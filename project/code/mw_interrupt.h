#ifndef MW_INTERRUPT_H
#define MW_INTERRUPT_H

#include "common_typedef.h"

extern volatile uint8 motion_running; //  ISR 运行标志位

void PIT_CH0_Callback(void);

void PIT_CH18_Callback(void);

#endif // MW_INTERRUPT_H
