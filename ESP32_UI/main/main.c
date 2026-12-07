/**
 * @file    main.c
 * @brief   ES3C28P ESP32-S3 2.8" 智能小车触摸屏 + BLE 透传入口
 */

#include "app_ble_bridge.h"
#include "app_car_state.h"
#include "app_uart_stm32.h"
#include "app_ui.h"
#include "app_web_server.h"
#include "esp_log.h"
#include "nvs_flash.h"

static const char *TAG = "main";

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_LOGI(TAG, "Starting Reach_Car ESP32-S3 UI + Wi-Fi/WS + BLE Bridge");

    app_car_state_init();
    app_uart_stm32_init();  /* Core 0: P2 UART0 <-> STM32 USART3 */
    app_web_server_init();  /* Core 0: Wi-Fi SoftAP Reach_Car + HTTP/WS @ 192.168.4.1 */
    app_ble_bridge_init();  /* Core 0: NimBLE Reach_Car (FFF0/FFF1/FFF2) */
    app_ui_start();         /* Core 1: 40MHz SPI DMA + LVGL 9 60FPS UI */
}
