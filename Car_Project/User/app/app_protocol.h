/**
 * @file    app_protocol.h
 * @brief   USART3 双向 ASCII 通信协议（兼容 reach_car_ble_ui 与 ESP32-S3 2.8 寸屏）
 */

#ifndef APP_PROTOCOL_H
#define APP_PROTOCOL_H

#include "board_config.h"

void app_protocol_init(void);
void app_protocol_poll(void);
void app_protocol_send_stat(void);
void app_protocol_send_track(void);
void app_protocol_send_env(void);
void app_protocol_send_servo(void);
void app_protocol_send_params(void);
void app_protocol_send_telemetry(void);
void app_protocol_notify_env_cal_done(void);
void app_protocol_notify_surface_cal_done(bool is_white, uint8_t val);
void app_protocol_notify_th_cal_done(bool ok, uint8_t th, uint8_t min_v, uint8_t max_v);
void app_protocol_notify_cal_failed(char tag);

#endif /* APP_PROTOCOL_H */
