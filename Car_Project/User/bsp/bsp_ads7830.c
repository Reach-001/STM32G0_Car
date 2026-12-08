/**
 * @file    bsp_ads7830.c
 * @brief   ADS7830 8 位 8 通道 I2C ADC 驱动实现
 *
 * 支持两种模式（由 board_config.h 中 ADS7830_SWAP_SCL_SDA 控制）:
 *   - ADS7830_SWAP_SCL_SDA == 1: 开漏软件 I2C，PB9=SCL, PB8=SDA（适配主板 U14 与循迹板 U3 线序交叉）
 *   - ADS7830_SWAP_SCL_SDA == 0: STM32 HAL 硬件 I2C1（PB8=SCL, PB9=SDA）
 */

#include "bsp_ads7830.h"

#define ADS7830_CONTROL_BYTE(channel_cmd, power_mode) \
    ((uint8_t)((((uint8_t)(channel_cmd)) << 4U) | (((uint8_t)(power_mode)) << 2U)))

static ads7830_channel_cmd_t ads7830_single_cmd(uint8_t channel)
{
    if ((channel & 0x01U) == 0U)
    {
        return (ads7830_channel_cmd_t)(ADS7830_SINGLE_CH0 + (channel >> 1U));
    }
    return (ads7830_channel_cmd_t)(ADS7830_SINGLE_CH1 + ((channel - 1U) >> 1U));
}

#if ADS7830_SWAP_SCL_SDA

/* PB9 = SCL, PB8 = SDA (开漏输出，依赖循迹板 2k 上拉) */
#define SW_SCL_HIGH()   (GPIOB->BSRR = GPIO_PIN_9)
#define SW_SCL_LOW()    (GPIOB->BRR  = GPIO_PIN_9)
#define SW_SDA_HIGH()   (GPIOB->BSRR = GPIO_PIN_8)
#define SW_SDA_LOW()    (GPIOB->BRR  = GPIO_PIN_8)
#define SW_SDA_READ()   (((GPIOB->IDR & GPIO_PIN_8) != 0U) ? 1U : 0U)

static void sw_i2c_delay(void)
{
    /* 64MHz 下约 2.5us 半周期 -> ~200kHz I2C */
    for (volatile uint32_t i = 0U; i < 28U; i++)
    {
        __NOP();
    }
}

static void sw_i2c_init_pins(void)
{
    (void)HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    sw_i2c_delay();
}

static void sw_i2c_start(void)
{
    SW_SDA_HIGH();
    sw_i2c_delay();
    SW_SCL_HIGH();
    sw_i2c_delay();
    SW_SDA_LOW();
    sw_i2c_delay();
    SW_SCL_LOW();
    sw_i2c_delay();
}

static void sw_i2c_stop(void)
{
    SW_SDA_LOW();
    sw_i2c_delay();
    SW_SCL_HIGH();
    sw_i2c_delay();
    SW_SDA_HIGH();
    sw_i2c_delay();
}

static uint8_t sw_i2c_write_byte(uint8_t byte)
{
    for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U)
    {
        if ((byte & mask) != 0U)
        {
            SW_SDA_HIGH();
        }
        else
        {
            SW_SDA_LOW();
        }
        sw_i2c_delay();
        SW_SCL_HIGH();
        sw_i2c_delay();
        SW_SCL_LOW();
    }

    /* 释放 SDA 读取第 9 位 ACK (低电平有效) */
    SW_SDA_HIGH();
    sw_i2c_delay();
    SW_SCL_HIGH();
    sw_i2c_delay();
    uint8_t ack = (SW_SDA_READ() == 0U) ? 1U : 0U;
    SW_SCL_LOW();
    sw_i2c_delay();
    return ack;
}

static uint8_t sw_i2c_read_byte(uint8_t nack)
{
    uint8_t val = 0U;
    SW_SDA_HIGH();

    for (uint8_t i = 0U; i < 8U; i++)
    {
        sw_i2c_delay();
        SW_SCL_HIGH();
        sw_i2c_delay();
        val = (uint8_t)((val << 1U) | SW_SDA_READ());
        SW_SCL_LOW();
    }

    if (nack != 0U)
    {
        SW_SDA_HIGH();
    }
    else
    {
        SW_SDA_LOW();
    }
    sw_i2c_delay();
    SW_SCL_HIGH();
    sw_i2c_delay();
    SW_SCL_LOW();
    SW_SDA_HIGH();
    sw_i2c_delay();
    return val;
}

#endif /* ADS7830_SWAP_SCL_SDA */

void bsp_ads7830_init(ads7830_dev_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit, uint32_t timeout_ms)
{
    if (dev == NULL)
    {
        return;
    }
    dev->hi2c = hi2c;
    dev->addr_7bit = addr_7bit;
    dev->timeout_ms = (timeout_ms > 0U) ? timeout_ms : 10U;

#if ADS7830_SWAP_SCL_SDA
    sw_i2c_init_pins();
#endif
}

uint8_t bsp_ads7830_is_ready(const ads7830_dev_t *dev)
{
    if (dev == NULL)
    {
        return ADS7830_STATUS_ERROR;
    }

#if ADS7830_SWAP_SCL_SDA
    sw_i2c_start();
    uint8_t ack = sw_i2c_write_byte((uint8_t)(dev->addr_7bit << 1U));
    sw_i2c_stop();
    return (ack != 0U) ? ADS7830_STATUS_OK : ADS7830_STATUS_ERROR;
#else
    if (dev->hi2c == NULL)
    {
        return ADS7830_STATUS_ERROR;
    }
    HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(dev->hi2c,
                                                     (uint16_t)(dev->addr_7bit << 1U),
                                                     1U,
                                                     dev->timeout_ms);
    return (status == HAL_OK) ? ADS7830_STATUS_OK : ADS7830_STATUS_ERROR;
#endif
}

uint8_t bsp_ads7830_read_command(const ads7830_dev_t *dev,
                                 ads7830_channel_cmd_t channel_cmd,
                                 ads7830_power_mode_t power_mode,
                                 uint8_t *value)
{
    if (dev == NULL || value == NULL)
    {
        return ADS7830_STATUS_ERROR;
    }

    uint8_t cmd = ADS7830_CONTROL_BYTE(channel_cmd, power_mode);

#if ADS7830_SWAP_SCL_SDA
    sw_i2c_start();
    if (sw_i2c_write_byte((uint8_t)(dev->addr_7bit << 1U)) == 0U)
    {
        sw_i2c_stop();
        return ADS7830_STATUS_ERROR;
    }
    if (sw_i2c_write_byte(cmd) == 0U)
    {
        sw_i2c_stop();
        return ADS7830_STATUS_ERROR;
    }

    /* 重复 START 读回 1 字节转换结果 */
    sw_i2c_start();
    if (sw_i2c_write_byte((uint8_t)((dev->addr_7bit << 1U) | 0x01U)) == 0U)
    {
        sw_i2c_stop();
        return ADS7830_STATUS_ERROR;
    }
    *value = sw_i2c_read_byte(1U);
    sw_i2c_stop();
    return ADS7830_STATUS_OK;
#else
    if (dev->hi2c == NULL)
    {
        return ADS7830_STATUS_ERROR;
    }
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(dev->hi2c,
                                                (uint16_t)(dev->addr_7bit << 1U),
                                                (uint16_t)cmd,
                                                I2C_MEMADD_SIZE_8BIT,
                                                value,
                                                1U,
                                                dev->timeout_ms);
    return (status == HAL_OK) ? ADS7830_STATUS_OK : ADS7830_STATUS_ERROR;
#endif
}

uint8_t bsp_ads7830_read_single(const ads7830_dev_t *dev,
                                uint8_t channel,
                                ads7830_power_mode_t power_mode,
                                uint8_t *value)
{
    if (channel >= ADS7830_CHANNEL_COUNT)
    {
        return ADS7830_STATUS_ERROR;
    }

    return bsp_ads7830_read_command(dev, ads7830_single_cmd(channel), power_mode, value);
}
