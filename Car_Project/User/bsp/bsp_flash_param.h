/**
 * @file    bsp_flash_param.h
 * @brief   STM32G071 内部 Flash Page 63 (2 KB) 掉电参数读写驱动
 */

#ifndef BSP_FLASH_PARAM_H
#define BSP_FLASH_PARAM_H

#include "board_config.h"

bool bsp_flash_param_read(void *dst, size_t size);
bool bsp_flash_param_write(const void *src, size_t size);

#endif /* BSP_FLASH_PARAM_H */
