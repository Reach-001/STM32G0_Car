/**
 * @file    bsp_battery.h
 * @brief   3S 电池电压检测驱动 (ADC1_IN10 PB2, 68k/15k 分压)
 */

#ifndef BSP_BATTERY_H
#define BSP_BATTERY_H

#include "board_config.h"

typedef struct
{
    uint16_t raw_adc;       /* 12 位原始 ADC 值 */
    uint16_t voltage_mv;    /* 滤波后的电池电压 (mV) */
    uint8_t  percent;       /* 估算电量百分比 (0..100) */
    bool     low_alarm;     /* 低压滞回告警标志 */
} bsp_battery_info_t;

void                      bsp_battery_init(void);
void                      bsp_battery_poll(void);
const bsp_battery_info_t *bsp_battery_get_info(void);

#endif /* BSP_BATTERY_H */
