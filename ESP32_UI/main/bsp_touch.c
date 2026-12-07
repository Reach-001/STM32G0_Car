/**
 * @file    bsp_touch.c
 * @brief   FT6336G 电容触摸实现（I2C0 400kHz，横屏 swap_xy + invert_y 坐标映射）
 */

#include "bsp_touch.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "bsp_touch";

/* 实测 ES3C28P 2.8" FT6336G 短边有效量程为 0..220 (下边=0, 上边=220) */
#define TOUCH_RAW_X_MIN         0
#define TOUCH_RAW_X_MAX         220

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_ft_dev = NULL;
static int16_t                 s_last_x = 0;
static int16_t                 s_last_y = 0;
static bool                    s_ready = false;

static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;

    if (!s_ready || s_ft_dev == NULL)
    {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    uint8_t reg = 0x02; /* FT6336 TD_STATUS + P1_XH..P1_YL */
    uint8_t buf[5] = {0};
    esp_err_t ret = i2c_master_transmit_receive(s_ft_dev, &reg, 1, buf, sizeof(buf), 15);
    uint8_t points = buf[0] & 0x0F;

    if (ret == ESP_OK && points >= 1 && points <= 2)
    {
        int16_t raw_x = (int16_t)(((buf[1] & 0x0F) << 8) | buf[2]);
        int16_t raw_y = (int16_t)(((buf[3] & 0x0F) << 8) | buf[4]);

        /* 核对 ES3C28P 横屏 MADCTL=0x28: SWAP_XY + 线性校准 INVERT_Y */
        int16_t x = raw_y;
        int32_t y_num = (int32_t)(TOUCH_RAW_X_MAX - raw_x) * (LCD_V_RES - 1);
        int16_t y = (int16_t)(y_num / (TOUCH_RAW_X_MAX - TOUCH_RAW_X_MIN));

        if (x < 0) x = 0;
        if (x >= LCD_H_RES) x = LCD_H_RES - 1;
        if (y < 0) y = 0;
        if (y >= LCD_V_RES) y = LCD_V_RES - 1;

        s_last_x = x;
        s_last_y = y;
        data->point.x = x;
        data->point.y = y;
        data->state = LV_INDEV_STATE_PRESSED;
    }
    else
    {
        data->point.x = s_last_x;
        data->point.y = s_last_y;
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

lv_indev_t *bsp_touch_init(lv_display_t *disp)
{
    /* 复位 FT6336G (GPIO18 低电平有效，上电稳定约需 300ms) */
    gpio_config_t rst_cfg = {
        .pin_bit_mask = (1ULL << TOUCH_PIN_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&rst_cfg));
    gpio_set_level(TOUCH_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(TOUCH_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(300));

    /* INT 引脚设为输入 */
    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << TOUCH_PIN_INT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&int_cfg));

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = TOUCH_I2C_PORT,
        .sda_io_num = TOUCH_I2C_SDA,
        .scl_io_num = TOUCH_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_i2c_bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TOUCH_I2C_ADDR,
        .scl_speed_hz = TOUCH_I2C_CLK_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_ft_dev));

    uint8_t reg = 0xA8; /* Chip vendor ID */
    uint8_t chip_id = 0;
    if (i2c_master_transmit_receive(s_ft_dev, &reg, 1, &chip_id, 1, 50) == ESP_OK)
    {
        s_ready = true;
        ESP_LOGI(TAG, "FT6336G ready (ID=0x%02X)", chip_id);
    }
    else
    {
        ESP_LOGW(TAG, "FT6336G not responding on I2C0 (addr 0x38)");
    }

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_display(indev, disp);
    lv_indev_set_read_cb(indev, touch_read_cb);
    return indev;
}
