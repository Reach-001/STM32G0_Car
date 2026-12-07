/**
 * @file    app_ble_bridge.h
 * @brief   NimBLE 透传服务 Reach_Car (FFF0 / FFF1 Notify / FFF2 Write)
 *          兼容 https://github.com/Reach-001/reach_car_ble_ui
 */

#ifndef APP_BLE_BRIDGE_H
#define APP_BLE_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

void app_ble_bridge_init(void);
void app_ble_bridge_notify_text(const char *text);

#endif /* APP_BLE_BRIDGE_H */
