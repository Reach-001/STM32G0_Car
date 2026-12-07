/**
 * @file    bsp_ads7830.h
 * @brief   ADS7830 8 位 8 通道 I2C ADC 驱动 (移植自 OLED_Test1.0，适配 STM32 HAL 硬件 I2C)
 */

#ifndef BSP_ADS7830_H
#define BSP_ADS7830_H

#include "board_config.h"
#include "i2c.h"

#define ADS7830_CHANNEL_COUNT           8U
#define ADS7830_STATUS_OK               0U
#define ADS7830_STATUS_ERROR            1U

typedef enum
{
    ADS7830_POWER_DOWN_BETWEEN_CONVERSIONS = 0x00U,
    ADS7830_INTERNAL_REF_OFF_ADC_ON        = 0x01U,
    ADS7830_INTERNAL_REF_ON_ADC_OFF        = 0x02U,
    ADS7830_INTERNAL_REF_ON_ADC_ON         = 0x03U,
} ads7830_power_mode_t;

/* 单端通道编码按 ADS7830 数据手册交错排列，优先调用 bsp_ads7830_read_single() */
typedef enum
{
    ADS7830_DIFF_CH0_CH1 = 0x00U,
    ADS7830_DIFF_CH2_CH3 = 0x01U,
    ADS7830_DIFF_CH4_CH5 = 0x02U,
    ADS7830_DIFF_CH6_CH7 = 0x03U,
    ADS7830_DIFF_CH1_CH0 = 0x04U,
    ADS7830_DIFF_CH3_CH2 = 0x05U,
    ADS7830_DIFF_CH5_CH4 = 0x06U,
    ADS7830_DIFF_CH7_CH6 = 0x07U,
    ADS7830_SINGLE_CH0   = 0x08U,
    ADS7830_SINGLE_CH2   = 0x09U,
    ADS7830_SINGLE_CH4   = 0x0AU,
    ADS7830_SINGLE_CH6   = 0x0BU,
    ADS7830_SINGLE_CH1   = 0x0CU,
    ADS7830_SINGLE_CH3   = 0x0DU,
    ADS7830_SINGLE_CH5   = 0x0EU,
    ADS7830_SINGLE_CH7   = 0x0FU,
} ads7830_channel_cmd_t;

typedef struct
{
    I2C_HandleTypeDef *hi2c;
    uint8_t            addr_7bit;
    uint32_t           timeout_ms;
} ads7830_dev_t;

void    bsp_ads7830_init(ads7830_dev_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit, uint32_t timeout_ms);
uint8_t bsp_ads7830_is_ready(const ads7830_dev_t *dev);
uint8_t bsp_ads7830_read_command(const ads7830_dev_t *dev,
                                 ads7830_channel_cmd_t channel_cmd,
                                 ads7830_power_mode_t power_mode,
                                 uint8_t *value);
uint8_t bsp_ads7830_read_single(const ads7830_dev_t *dev,
                                uint8_t channel,
                                ads7830_power_mode_t power_mode,
                                uint8_t *value);

#endif /* BSP_ADS7830_H */
