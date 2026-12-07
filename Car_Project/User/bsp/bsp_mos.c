/**
 * @file    bsp_mos.c
 * @brief   循迹红外发射管 MOS 开关驱动实现
 */

#include "bsp_mos.h"

static bool s_mos_on = false;

void bsp_mos_init(void)
{
    bsp_mos_set(false);
}

void bsp_mos_set(bool on)
{
    s_mos_on = on;
    HAL_GPIO_WritePin(MOS_GPIO_Port, MOS_Pin, on ? MOS_ACTIVE_LEVEL : MOS_INACTIVE_LEVEL);
}

bool bsp_mos_is_on(void)
{
    return s_mos_on;
}
