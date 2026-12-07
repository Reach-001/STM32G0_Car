/**
 * @file    bsp_io.h
 * @brief   板载 LED1/2 与 KEY1~3 非阻塞驱动
 */

#ifndef BSP_IO_H
#define BSP_IO_H

#include "board_config.h"

typedef enum
{
    BSP_KEY_1 = 0,
    BSP_KEY_2 = 1,
    BSP_KEY_3 = 2,
    BSP_KEY_COUNT = 3,
} bsp_key_id_t;

typedef enum
{
    BSP_KEY_EVT_NONE = 0,
    BSP_KEY_EVT_SHORT_PRESS,
    BSP_KEY_EVT_LONG_PRESS,
} bsp_key_event_t;

void            bsp_io_init(void);
void            bsp_led_set(uint8_t led_index, bool on);
void            bsp_led_toggle(uint8_t led_index);
void            bsp_key_scan_10ms(void);
bsp_key_event_t bsp_key_pop_event(bsp_key_id_t id);

#endif /* BSP_IO_H */
