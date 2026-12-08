/**
 * @file    app_web_server.h
 * @brief   ESP32-S3 Wi-Fi SoftAP (Reach_Car) + HTTP 内置网页 + WebSocket 实时桥接
 */

#ifndef APP_WEB_SERVER_H
#define APP_WEB_SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAR_WIFI_AP_SSID        "Reach_Car"
#define CAR_WIFI_AP_PASS        "12345678"
#define CAR_WIFI_AP_CHANNEL     6
#define CAR_WIFI_AP_MAX_CONN    4
#define CAR_WIFI_SSID_MAX_LEN   24
#define CAR_WIFI_PASS_MAX_LEN   24

void app_web_server_init(void);
void app_web_server_broadcast_text(const char *text);
bool app_web_server_set_ap_config(const char *ssid, const char *pass, char *err_buf, size_t err_sz);

#endif /* APP_WEB_SERVER_H */
