/**
 * @file    bsp_encoder.c
 * @brief   MD310Z20 双路正交编码器测速实现
 *
 * 采用差分读取（记录上次计数器值，避免清零 CNT 造成边沿丢失）：
 *   TIM2 为 32 位计数器，直接 uint32_t 差分转 int32_t；
 *   TIM3 为 16 位计数器，uint16_t 差分转 int16_t 再扩展至 int32_t。
 */

#include "bsp_encoder.h"
#include "tim.h"

static uint32_t s_last_cnt_left = 0U;
static uint16_t s_last_cnt_right = 0U;

void bsp_encoder_init(void)
{
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }
    bsp_encoder_reset_all();
}

void bsp_encoder_reset_all(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    s_last_cnt_left = 0U;
    s_last_cnt_right = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

int32_t bsp_encoder_get_delta(bsp_encoder_id_t id)
{
    int32_t delta;

    if (id == ENCODER_LEFT)
    {
        uint32_t now = __HAL_TIM_GET_COUNTER(&htim2);
        delta = (int32_t)(now - s_last_cnt_left);
        s_last_cnt_left = now;
        return delta * ENCODER_LEFT_SIGN;
    }

    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    delta = (int32_t)(int16_t)(now - s_last_cnt_right);
    s_last_cnt_right = now;
    return delta * ENCODER_RIGHT_SIGN;
}

float bsp_encoder_delta_to_mms(int32_t delta_counts, uint32_t dt_ms)
{
    if (dt_ms == 0U)
    {
        return 0.0f;
    }
    /* mm/s = delta * (周长 / 每圈脉冲数) * (1000 / dt_ms) */
    const float mm_per_count = WHEEL_CIRCUMFERENCE_MM / (float)ENCODER_COUNTS_PER_REV;
    return ((float)delta_counts * mm_per_count * 1000.0f) / (float)dt_ms;
}
