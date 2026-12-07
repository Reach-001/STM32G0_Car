/**
 * @file    bsp_touch.h
 * @brief   ES3C28P FT6336G 电容触摸驱动 (ESP-IDF v6.0 i2c_master + LVGL 9)
 */

#ifndef BSP_TOUCH_H
#define BSP_TOUCH_H

#include "lvgl.h"

lv_indev_t *bsp_touch_init(lv_display_t *disp);

#endif /* BSP_TOUCH_H */
