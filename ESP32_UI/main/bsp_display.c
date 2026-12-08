/**
 * @file    bsp_display.c
 * @brief   ILI9341V 40MHz SPI DMA + 内部 SRAM 双缓冲异步刷新 + LEDC 背光实现
 */

#include "bsp_display.h"
#include "board_pins.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "bsp_display";

static esp_lcd_panel_io_handle_t s_io_handle = NULL;
static lv_display_t             *s_disp = NULL;
static uint8_t                   s_backlight_pct = 85;
static volatile bool             s_flushing = false;

typedef struct
{
    uint8_t cmd;
    uint8_t data[16];
    uint8_t len;
    uint8_t delay_ms;
} lcd_cmd_t;

/* 厂家验证的 2.8" IPS ILI9341V 初始化序列（含 0x21 反色与 0x36=0x28 横屏 320x240） */
static const lcd_cmd_t s_ili9341v_init[] = {
    { 0x01, {0}, 0, 100 }, /* Software Reset */
    { 0xCF, {0x00, 0xC1, 0x30}, 3, 0 },
    { 0xED, {0x64, 0x03, 0x12, 0x81}, 4, 0 },
    { 0xE8, {0x85, 0x00, 0x78}, 3, 0 },
    { 0xCB, {0x39, 0x2C, 0x00, 0x34, 0x02}, 5, 0 },
    { 0xF7, {0x20}, 1, 0 },
    { 0xEA, {0x00, 0x00}, 2, 0 },
    { 0xC0, {0x13}, 1, 0 },
    { 0xC1, {0x13}, 1, 0 },
    { 0xC5, {0x22, 0x35}, 2, 0 },
    { 0xC7, {0xBD}, 1, 0 },
    { 0x21, {0}, 0, 0 }, /* IPS Display Inversion ON */
    { 0x36, {0x28}, 1, 0 }, /* Landscape 320x240: MV=1, BGR=1 */
    { 0xB6, {0x0A, 0x82}, 2, 0 },
    { 0x3A, {0x55}, 1, 0 }, /* 16-bit RGB565 */
    { 0xF6, {0x01, 0x30}, 2, 0 },
    { 0xB1, {0x00, 0x1B}, 2, 0 },
    { 0xF2, {0x00}, 1, 0 },
    { 0x26, {0x01}, 1, 0 },
    { 0xE0, {0x0F, 0x35, 0x31, 0x0B, 0x0F, 0x06, 0x49, 0xA7, 0x33, 0x07, 0x0F, 0x03, 0x0C, 0x0A, 0x00}, 15, 0 },
    { 0xE1, {0x00, 0x0A, 0x0F, 0x04, 0x11, 0x08, 0x36, 0x58, 0x4D, 0x07, 0x10, 0x0C, 0x32, 0x34, 0x0F}, 15, 0 },
    { 0x11, {0}, 0, 120 }, /* Sleep Out */
    { 0x29, {0}, 0, 20 },  /* Display ON */
};

static bool IRAM_ATTR lcd_on_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                              esp_lcd_panel_io_event_data_t *edata,
                                              void *user_ctx)
{
    (void)panel_io;
    (void)edata;
    s_flushing = false;
    lv_display_t *disp = (lv_display_t *)user_ctx;
    if (disp != NULL)
    {
        lv_display_flush_ready(disp);
    }
    return false;
}

static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    (void)disp;
    uint32_t w = (uint32_t)(area->x2 - area->x1 + 1);
    uint32_t h = (uint32_t)(area->y2 - area->y1 + 1);
    uint32_t px_cnt = w * h;

    /* ILI9341V SPI 期望大端 RGB565，就地字节交换后异步提交 DMA */
    lv_draw_sw_rgb565_swap(px_map, px_cnt);

    uint8_t col[4] = {
        (uint8_t)((area->x1 >> 8) & 0xFF), (uint8_t)(area->x1 & 0xFF),
        (uint8_t)((area->x2 >> 8) & 0xFF), (uint8_t)(area->x2 & 0xFF),
    };
    uint8_t row[4] = {
        (uint8_t)((area->y1 >> 8) & 0xFF), (uint8_t)(area->y1 & 0xFF),
        (uint8_t)((area->y2 >> 8) & 0xFF), (uint8_t)(area->y2 & 0xFF),
    };

    s_flushing = true;
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(s_io_handle, 0x2A, col, sizeof(col)));
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(s_io_handle, 0x2B, row, sizeof(row)));
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_color(s_io_handle, 0x2C, px_map, px_cnt * 2U));
}

void bsp_display_wait_flush_done(void)
{
    for (int i = 0; i < 50 && s_flushing; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void backlight_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_cfg = {
        .gpio_num = LCD_PIN_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

void bsp_display_set_backlight(uint8_t percent)
{
    if (percent < 10U) percent = 10U;
    if (percent > 100U) percent = 100U;
    s_backlight_pct = percent;

    uint32_t duty = ((uint32_t)percent * 1023U) / 100U;
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

uint8_t bsp_display_get_backlight(void)
{
    return s_backlight_pct;
}

lv_display_t *bsp_display_init(void)
{
    backlight_init();

    const size_t buf_pixels = (size_t)LCD_H_RES * (size_t)LCD_LVGL_BUF_LINES;
    const size_t buf_bytes = buf_pixels * 2U;

    spi_bus_config_t buscfg = {
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = LCD_PIN_MISO,
        .sclk_io_num = LCD_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = (int)(buf_bytes + 64U),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    s_disp = lv_display_create(LCD_H_RES, LCD_V_RES);
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = LCD_PIN_DC,
        .cs_gpio_num = LCD_PIN_CS,
        .pclk_hz = LCD_SPI_CLK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
        .on_color_trans_done = lcd_on_color_trans_done,
        .user_ctx = s_disp,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_cfg, &s_io_handle));

    for (size_t i = 0; i < sizeof(s_ili9341v_init) / sizeof(s_ili9341v_init[0]); i++)
    {
        const lcd_cmd_t *c = &s_ili9341v_init[i];
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(s_io_handle, c->cmd, c->len ? c->data : NULL, c->len));
        if (c->delay_ms > 0)
        {
            vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
        }
    }

    /* 内部 SRAM 双 DMA 缓冲：CPU 渲染一块的同时 SPI DMA 异步刷另一块 */
    void *buf1 = heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    void *buf2 = heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (buf1 == NULL || buf2 == NULL)
    {
        ESP_LOGE(TAG, "Failed to allocate internal DMA buffers (%u bytes x2)", (unsigned)buf_bytes);
        abort();
    }

    lv_display_set_buffers(s_disp, buf1, buf2, (uint32_t)buf_bytes, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(s_disp, lvgl_flush_cb);

    bsp_display_set_backlight(85);
    ESP_LOGI(TAG, "ILI9341V 320x240 ready @ %d MHz SPI DMA", LCD_SPI_CLK_HZ / 1000000);
    return s_disp;
}
