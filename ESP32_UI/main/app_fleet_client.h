/**
 * @file    app_fleet_client.h
 * @brief   NVS 车队配网 + Wi-Fi STA 连路由 + RFC 6455 WebSocket 车队中枢客户端
 */

#ifndef APP_FLEET_CLIENT_H
#define APP_FLEET_CLIENT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    char     car_id[20];
    char     sta_ssid[33];
    char     sta_pass[65];
    char     hub_host[64];
    uint16_t hub_port;
    bool     enabled;
} fleet_cfg_t;

void app_fleet_client_init(void);
void app_fleet_client_get_cfg(fleet_cfg_t *out);
bool app_fleet_client_save_and_apply(const fleet_cfg_t *cfg, bool update_pass);
void app_fleet_client_on_sta_got_ip(const char *ip_str);
void app_fleet_client_on_sta_lost_ip(void);
void app_fleet_client_send_text(const char *line);
bool app_fleet_client_is_online(void);

#endif /* APP_FLEET_CLIENT_H */
