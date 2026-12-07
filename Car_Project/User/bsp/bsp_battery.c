/**
 * @file    bsp_battery.c
 * @brief   3S 电池电压检测实现（长采样时间 + 滑动平均 + 3S 电量曲线 + 滞回低压告警）
 */

#include "bsp_battery.h"
#include "adc.h"
#include <string.h>

static bsp_battery_info_t s_bat;
static uint16_t           s_ring[BAT_FILTER_DEPTH];
static uint8_t            s_ring_idx = 0U;
static uint8_t            s_ring_count = 0U;
static uint32_t           s_ring_sum = 0U;

static uint8_t battery_mv_to_percent_3s(uint16_t mv)
{
    /* 3S LiPo 典型开路/轻载放电曲线分段线性近似 (mV -> %) */
    static const uint16_t lut_mv[]  = { 9900U, 10500U, 10800U, 11100U, 11400U, 11700U, 12000U, 12300U, 12600U };
    static const uint8_t  lut_pct[] = { 0U,    10U,    20U,    35U,    50U,    65U,    80U,    92U,    100U };
    const size_t n = sizeof(lut_mv) / sizeof(lut_mv[0]);

    if (mv <= lut_mv[0])
    {
        return 0U;
    }
    if (mv >= lut_mv[n - 1U])
    {
        return 100U;
    }

    for (size_t i = 0U; i < n - 1U; i++)
    {
        if (mv < lut_mv[i + 1U])
        {
            uint32_t span_mv = (uint32_t)(lut_mv[i + 1U] - lut_mv[i]);
            uint32_t span_pct = (uint32_t)(lut_pct[i + 1U] - lut_pct[i]);
            uint32_t offset = (uint32_t)(mv - lut_mv[i]);
            return (uint8_t)(lut_pct[i] + (offset * span_pct) / span_mv);
        }
    }
    return 100U;
}

static uint16_t battery_adc_to_mv(uint16_t raw)
{
    /* Vbat(mV) = raw * Vref(mV) * (R_top + R_bot) / (4095 * R_bot) */
    uint32_t num = (uint32_t)raw * BAT_VREF_MV * (BAT_DIV_R_TOP_K + BAT_DIV_R_BOT_K);
    uint32_t den = (uint32_t)BAT_ADC_MAX * BAT_DIV_R_BOT_K;
    return (uint16_t)((num + (den / 2U)) / den);
}

void bsp_battery_init(void)
{
    memset(&s_bat, 0, sizeof(s_bat));
    memset(s_ring, 0, sizeof(s_ring));
    s_ring_idx = 0U;
    s_ring_count = 0U;
    s_ring_sum = 0U;

    /* 68k//15k 约 12.3k 源阻抗，将采样时间从 1.5 cycles 提高至 160.5 cycles (约 5us) 提升精度 */
    hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;
    hadc1.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_160CYCLES_5;
    if (HAL_ADC_Init(&hadc1) == HAL_OK)
    {
        ADC_ChannelConfTypeDef sConfig = {0};
        sConfig.Channel = ADC_CHANNEL_10;
        sConfig.Rank = ADC_REGULAR_RANK_1;
        sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
        (void)HAL_ADC_ConfigChannel(&hadc1, &sConfig);
    }

    (void)HAL_ADCEx_Calibration_Start(&hadc1);

    /* 上电预采一次，确保首个状态帧就有有效电压 */
    bsp_battery_poll();
}

void bsp_battery_poll(void)
{
    if (HAL_ADC_Start(&hadc1) == HAL_OK)
    {
        if (HAL_ADC_PollForConversion(&hadc1, 2U) == HAL_OK)
        {
            uint16_t raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
            uint16_t mv = battery_adc_to_mv(raw);

            s_bat.raw_adc = raw;

            if (s_ring_count < BAT_FILTER_DEPTH)
            {
                s_ring[s_ring_idx] = mv;
                s_ring_sum += mv;
                s_ring_count++;
            }
            else
            {
                s_ring_sum -= s_ring[s_ring_idx];
                s_ring[s_ring_idx] = mv;
                s_ring_sum += mv;
            }
            s_ring_idx = (uint8_t)((s_ring_idx + 1U) % BAT_FILTER_DEPTH);

            s_bat.voltage_mv = (uint16_t)(s_ring_sum / s_ring_count);
            s_bat.percent = battery_mv_to_percent_3s(s_bat.voltage_mv);

            /* 带滞回的低压判断（电压 > 5V 时才判为接了电池，防止仅接 USB 调试时误报） */
            if (s_bat.voltage_mv > 5000U)
            {
                if (!s_bat.low_alarm && s_bat.voltage_mv <= BAT_LOW_ON_MV)
                {
                    s_bat.low_alarm = true;
                }
                else if (s_bat.low_alarm && s_bat.voltage_mv >= BAT_LOW_OFF_MV)
                {
                    s_bat.low_alarm = false;
                }
            }
            else
            {
                s_bat.low_alarm = false;
            }
        }
        (void)HAL_ADC_Stop(&hadc1);
    }
}

const bsp_battery_info_t *bsp_battery_get_info(void)
{
    return &s_bat;
}
