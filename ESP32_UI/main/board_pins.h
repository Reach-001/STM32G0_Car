/**
 * @file    board_pins.h
 * @brief   ES3C28P / ES3N28P (2.8" IPS ILI9341V + FT6336G + P2 UART0) 引脚定义
 */

#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/uart.h"

/* 横屏分辨率 (ILI9341V Landscape, MADCTL=0x28) */
#define LCD_H_RES                   320
#define LCD_V_RES                   240

/* LCD SPI2 (核对 ES3C28P IO 分配表与厂家 sdkconfig) */
#define LCD_SPI_HOST                SPI2_HOST
#define LCD_SPI_CLK_HZ              (40 * 1000 * 1000)
#define LCD_PIN_CS                  GPIO_NUM_10
#define LCD_PIN_MOSI                GPIO_NUM_11
#define LCD_PIN_SCLK                GPIO_NUM_12
#define LCD_PIN_MISO                GPIO_NUM_13
#define LCD_PIN_DC                  GPIO_NUM_46
#define LCD_PIN_BL                  GPIO_NUM_45

/* 双 DMA 渲染条带高度 (内部 SRAM: 320 * 24 * 2 * 2 = 30.7 KB，与 Wi-Fi+BLE 共存充裕) */
#define LCD_LVGL_BUF_LINES          24

/* 电容触摸 FT6336G (I2C0 400kHz) */
#define TOUCH_I2C_PORT              0
#define TOUCH_I2C_SCL               GPIO_NUM_15
#define TOUCH_I2C_SDA               GPIO_NUM_16
#define TOUCH_PIN_INT               GPIO_NUM_17
#define TOUCH_PIN_RST               GPIO_NUM_18
#define TOUCH_I2C_ADDR              0x38
#define TOUCH_I2C_CLK_HZ            400000

/* 扩展口 P2 -> STM32 USART3 (PB10 TX / PB11 RX) */
#define STM32_UART_PORT             UART_NUM_0
#define STM32_UART_TX_PIN           GPIO_NUM_43
#define STM32_UART_RX_PIN           GPIO_NUM_44
#define STM32_UART_BAUD             115200

/* BLE 透传配置 (完全匹配 reach_car_ble_ui) */
#define BLE_DEVICE_NAME             "Reach_Car"
#define BLE_SVC_UUID16              0xFFF0
#define BLE_CHR_NOTIFY_UUID16       0xFFF1
#define BLE_CHR_WRITE_UUID16        0xFFF2

#endif /* BOARD_PINS_H */
