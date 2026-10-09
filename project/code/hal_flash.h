#ifndef _HAL_FLASH_H
#define _HAL_FLASH_H

#include "common_typedef.h"

#define FLASH_MAGIC_KEY 0x5A5A2026 // Flash 有效性魔数校验

void hal_flash_init(void);

uint8 hal_write_data_to_flash(void);

void hal_read_data_from_flash(void);

void hal_read_flag_from_flash(void);

#endif
