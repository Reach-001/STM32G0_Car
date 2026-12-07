/**
 * @file    bsp_encoder.h
 * @brief   MD310Z20 双路正交编码器测速驱动 (TIM2 左轮 / TIM3 右轮)
 */

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "board_config.h"

typedef enum
{
    ENCODER_LEFT = 0,
    ENCODER_RIGHT = 1,
} bsp_encoder_id_t;

void    bsp_encoder_init(void);
int32_t bsp_encoder_get_delta(bsp_encoder_id_t id);
void    bsp_encoder_reset_all(void);
float   bsp_encoder_delta_to_mms(int32_t delta_counts, uint32_t dt_ms);

#endif /* BSP_ENCODER_H */
