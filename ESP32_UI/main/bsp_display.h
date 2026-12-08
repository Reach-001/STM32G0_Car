/**
 * @file    bsp_display.h
 * @brief   ES3C28P ILI9341V 2.8" IPS (320x240 横屏) 40MHz 异步 DMA + LVGL 9 驱动
 */

#ifndef BSP_DISPLAY_H
#define BSP_DISPLAY_H

#include <stdint.h>
#include "lvgl.h"

lv_display_t *bsp_display_init(void);
void          bsp_display_set_backlight(uint8_t percent);
uint8_t       bsp_display_get_backlight(void);
void          bsp_display_wait_flush_done(void);

#endif /* BSP_DISPLAY_H */
