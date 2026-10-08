/* ±àÂëÆ÷·â×° */
#ifndef _HAL_ENCODER_H_
#define _HAL_ENCODER_H_

#include "common_typedef.h"

void hal_encoder_init(void);
int16 hal_encoder_get_count_left(void);
int16 hal_encoder_get_count_right(void);
int16 hal_encoder_get_count_back(void);
void hal_encoder_clear_all(void);

#endif
