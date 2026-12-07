/**
 * @file    bsp_mos.h
 * @brief   循迹红外发射管 MOS 开关驱动 (PB12 -> SI2302A NMOS)
 */

#ifndef BSP_MOS_H
#define BSP_MOS_H

#include "board_config.h"

void bsp_mos_init(void);
void bsp_mos_set(bool on);
bool bsp_mos_is_on(void);

#endif /* BSP_MOS_H */
