/**
 * @file    app_fleet_client.c
 * @brief   轻量 RFC 6455 WebSocket 车队客户端（纯 POSIX/LWIP Socket，零外部组件依赖，Core 0）
 */

#include "app_fleet_client.h"
#include "app_car_state.h"
#include "app_uart_stm32.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/select.h>

static const char *TAG = "fleet_cli";

typedef struct
{
    char data[176];
} fleet_tx_item_t;

static SemaphoreHandle_t s_cfg_mutex = NULL;
static QueueHandle_t     s_tx_queue = NULL;
static fleet_cfg_t       s_cfg;
static volatile bool     s_sta_has_ip = false;
static volatile bool     s_hub_online = false;
static volatile bool     s_force_reconnect = false;

static void load_cfg_from_nvs(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_cfg.car_id, sizeof(s_cfg.car_id), "CAR_%02X%02X", mac[4], mac[5]);
    s_cfg.hub_port = 8080;
    s_cfg.enabled = false;

    nvs_handle_t h;
    if (nvs_open("fleet", NVS_READONLY, &h) == ESP_OK)
    {
        size_t len = sizeof(s_cfg.car_id);
        (void)nvs_get_str(h, "car_id", s_cfg.car_id, &len);
        len = sizeof(s_cfg.sta_ssid);
        (void)nvs_get_str(h, "sta_ssid", s_cfg.sta_ssid, &len);
        len = sizeof(s_cfg.sta_pass);
        (void)nvs_get_str(h, "sta_pass", s_cfg.sta_pass, &len);
        len = sizeof(s_cfg.hub_host);
        (void)nvs_get_str(h, "hub_host", s_cfg.hub_host, &len);
        uint16_t port = 8080;
        if (nvs_get_u16(h, "hub_port", &port) == ESP_OK && port > 0)
        {
            s_cfg.hub_port = port;
        }
        uint8_t en = 0;
        if (nvs_get_u8(h, "enabled", &en) == ESP_OK)
        {
            s_cfg.enabled = (en != 0);
        }
        nvs_close(h);
    }

    app_car_state_lock();
    strncpy(app_car_state_mut_locked()->car_id, s_cfg.car_id, sizeof(app_car_state_mut_locked()->car_id) - 1);
    app_car_state_unlock();
}

static void apply_wifi_sta_config(const fleet_cfg_t *cfg)
{
    if (cfg->enabled && cfg->sta_ssid[0] != '\0')
    {
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, cfg->sta_ssid, sizeof(sta.sta.ssid) - 1);
        strncpy((char *)sta.sta.password, cfg->sta_pass, sizeof(sta.sta.password) - 1);
        sta.sta.threshold.authmode = (cfg->sta_pass[0] != '\0') ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
        (void)esp_wifi_disconnect();
        (void)esp_wifi_connect();
        ESP_LOGI(TAG, "APSTA enabled -> connecting to router '%s'", cfg->sta_ssid);
    }
    else
    {
        s_sta_has_ip = false;
        (void)esp_wifi_disconnect();
        (void)esp_wifi_set_mode(WIFI_MODE_AP);
        app_car_state_lock();
        app_car_state_mut_locked()->sta_ip[0] = '\0';
        app_car_state_mut_locked()->fleet_online = false;
        app_car_state_unlock();
        ESP_LOGI(TAG, "Fleet STA disabled -> AP-only mode");
    }
}

void app_fleet_client_get_cfg(fleet_cfg_t *out)
{
    if (out == NULL || s_cfg_mutex == NULL) return;
    xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
    *out = s_cfg;
    xSemaphoreGive(s_cfg_mutex);
}

bool app_fleet_client_save_and_apply(const fleet_cfg_t *cfg, bool update_pass)
{
    if (cfg == NULL || s_cfg_mutex == NULL) return false;

    fleet_cfg_t next;
    xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
    next = s_cfg;
    if (cfg->car_id[0] != '\0')
    {
        strncpy(next.car_id, cfg->car_id, sizeof(next.car_id) - 1);
        next.car_id[sizeof(next.car_id) - 1] = '\0';
    }
    strncpy(next.sta_ssid, cfg->sta_ssid, sizeof(next.sta_ssid) - 1);
    next.sta_ssid[sizeof(next.sta_ssid) - 1] = '\0';
    if (update_pass)
    {
        strncpy(next.sta_pass, cfg->sta_pass, sizeof(next.sta_pass) - 1);
        next.sta_pass[sizeof(next.sta_pass) - 1] = '\0';
    }
    strncpy(next.hub_host, cfg->hub_host, sizeof(next.hub_host) - 1);
    next.hub_host[sizeof(next.hub_host) - 1] = '\0';
    next.hub_port = (cfg->hub_port > 0) ? cfg->hub_port : 8080;
    next.enabled = cfg->enabled;
    s_cfg = next;
    xSemaphoreGive(s_cfg_mutex);

    nvs_handle_t h;
    if (nvs_open("fleet", NVS_READWRITE, &h) == ESP_OK)
    {
        (void)nvs_set_str(h, "car_id", next.car_id);
        (void)nvs_set_str(h, "sta_ssid", next.sta_ssid);
        (void)nvs_set_str(h, "sta_pass", next.sta_pass);
        (void)nvs_set_str(h, "hub_host", next.hub_host);
        (void)nvs_set_u16(h, "hub_port", next.hub_port);
        (void)nvs_set_u8(h, "enabled", next.enabled ? 1U : 0U);
        (void)nvs_commit(h);
        nvs_close(h);
    }

    app_car_state_lock();
    strncpy(app_car_state_mut_locked()->car_id, next.car_id, sizeof(app_car_state_mut_locked()->car_id) - 1);
    app_car_state_unlock();

    s_force_reconnect = true;
    apply_wifi_sta_config(&next);
    return true;
}

void app_fleet_client_on_sta_got_ip(const char *ip_str)
{
    s_sta_has_ip = true;
    app_car_state_lock();
    strncpy(app_car_state_mut_locked()->sta_ip, ip_str ? ip_str : "", sizeof(app_car_state_mut_locked()->sta_ip) - 1);
    app_car_state_unlock();
}

void app_fleet_client_on_sta_lost_ip(void)
{
    s_sta_has_ip = false;
    s_force_reconnect = true;
    app_car_state_lock();
    app_car_state_mut_locked()->sta_ip[0] = '\0';
    app_car_state_mut_locked()->fleet_online = false;
    app_car_state_unlock();
}

void app_fleet_client_send_text(const char *line)
{
    if (!s_hub_online || s_tx_queue == NULL || line == NULL) return;
    fleet_tx_item_t item;
    strncpy(item.data, line, sizeof(item.data) - 1);
    item.data[sizeof(item.data) - 1] = '\0';
    if (xQueueSend(s_tx_queue, &item, 0) != pdTRUE)
    {
        /* 队列满时丢弃最旧遥测帧，保证最新帧实时送达 */
        fleet_tx_item_t drop;
        (void)xQueueReceive(s_tx_queue, &drop, 0);
        (void)xQueueSend(s_tx_queue, &item, 0);
    }
}

bool app_fleet_client_is_online(void)
{
    return s_hub_online;
}

/* ---------------- 轻量 RFC 6455 客户端收发 ---------------- */
static bool send_all(int sock, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len)
    {
        int n = send(sock, buf + sent, len - sent, 0);
        if (n <= 0) return false;
        sent += (size_t)n;
    }
    return true;
}

static bool recv_exact(int sock, uint8_t *buf, size_t len)
{
    size_t got = 0;
    while (got < len)
    {
        int n = recv(sock, buf + got, len - got, 0);
        if (n <= 0) return false;
        got += (size_t)n;
    }
    return true;
}

static bool ws_send_masked(int sock, uint8_t opcode, const uint8_t *payload, size_t len)
{
    uint8_t hdr[10];
    size_t hlen = 0;
    hdr[0] = (uint8_t)(0x80U | (opcode & 0x0FU));
    if (len < 126U)
    {
        hdr[1] = (uint8_t)(0x80U | len);
        hlen = 2U;
    }
    else
    {
        hdr[1] = (uint8_t)(0x80U | 126U);
        hdr[2] = (uint8_t)((len >> 8) & 0xFFU);
        hdr[3] = (uint8_t)(len & 0xFFU);
        hlen = 4U;
    }

    uint32_t rnd = esp_random();
    uint8_t mask[4] = {
        (uint8_t)(rnd & 0xFFU),
        (uint8_t)((rnd >> 8) & 0xFFU),
        (uint8_t)((rnd >> 16) & 0xFFU),
        (uint8_t)((rnd >> 24) & 0xFFU),
    };
    memcpy(hdr + hlen, mask, 4);
    hlen += 4U;

    if (!send_all(sock, hdr, hlen)) return false;
    if (len == 0) return true;

    uint8_t tmp[256];
    size_t pos = 0;
    while (pos < len)
    {
        size_t chunk = (len - pos > sizeof(tmp)) ? sizeof(tmp) : (len - pos);
        for (size_t i = 0; i < chunk; i++)
        {
            tmp[i] = payload[pos + i] ^ mask[(pos + i) & 3U];
        }
        if (!send_all(sock, tmp, chunk)) return false;
        pos += chunk;
    }
    return true;
}

static int connect_and_handshake(const fleet_cfg_t *cfg)
{
    char port_str[8];
    snprintf(port_str, sizeof(port_str), "%u", (unsigned)cfg->hub_port);

    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
    struct addrinfo *res = NULL;
    if (getaddrinfo(cfg->hub_host, port_str, &hints, &res) != 0 || res == NULL)
    {
        return -1;
    }

    int sock = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (sock < 0)
    {
        freeaddrinfo(res);
        return -1;
    }

    struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    if (connect(sock, res->ai_addr, res->ai_addrlen) != 0)
    {
        close(sock);
        freeaddrinfo(res);
        return -1;
    }
    freeaddrinfo(res);

    char req[256];
    int n = snprintf(req, sizeof(req),
                     "GET /ws/car?id=%s HTTP/1.1\r\n"
                     "Host: %s:%u\r\n"
                     "Upgrade: websocket\r\n"
                     "Connection: Upgrade\r\n"
                     "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                     "Sec-WebSocket-Version: 13\r\n\r\n",
                     cfg->car_id, cfg->hub_host, (unsigned)cfg->hub_port);
    if (n <= 0 || !send_all(sock, (const uint8_t *)req, (size_t)n))
    {
        close(sock);
        return -1;
    }

    /* 读取 HTTP 101 握手头直到 \r\n\r\n */
    char resp[320];
    size_t rlen = 0;
    bool ok = false;
    while (rlen < sizeof(resp) - 1)
    {
        int r = recv(sock, resp + rlen, 1, 0);
        if (r <= 0) break;
        rlen++;
        resp[rlen] = '\0';
        if (rlen >= 4 && strcmp(resp + rlen - 4, "\r\n\r\n") == 0)
        {
            ok = (strstr(resp, " 101 ") != NULL);
            break;
        }
    }

    if (!ok)
    {
        close(sock);
        return -1;
    }
    return sock;
}

static void fleet_client_task(void *arg)
{
    (void)arg;
    while (1)
    {
        fleet_cfg_t cfg;
        app_fleet_client_get_cfg(&cfg);
        s_force_reconnect = false;

        if (!cfg.enabled || !s_sta_has_ip || cfg.hub_host[0] == '\0')
        {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        int sock = connect_and_handshake(&cfg);
        if (sock < 0)
        {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        s_hub_online = true;
        app_car_state_lock();
        app_car_state_mut_locked()->fleet_online = true;
        app_car_state_unlock();
        app_car_state_set_toast("车队中枢已上线");
        ESP_LOGI(TAG, "Connected to Fleet Hub ws://%s:%u/ws/car?id=%s",
                 cfg.hub_host, (unsigned)cfg.hub_port, cfg.car_id);

        uint32_t idle_ticks = 0;
        while (!s_force_reconnect && s_sta_has_ip)
        {
            /* 1. 优先发出队列中的 STM32 遥测/应答 */
            fleet_tx_item_t tx;
            bool tx_err = false;
            int burst = 0;
            while (burst < 8 && xQueueReceive(s_tx_queue, &tx, 0) == pdTRUE)
            {
                if (!ws_send_masked(sock, 0x1, (const uint8_t *)tx.data, strlen(tx.data)))
                {
                    tx_err = true;
                    break;
                }
                burst++;
            }
            if (tx_err) break;

            /* 2. 使用 select 非阻塞轮询下行指令 (20ms 超时) */
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(sock, &rfds);
            struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 };
            int sel = select(sock + 1, &rfds, NULL, NULL, &tv);
            if (sel < 0)
            {
                break;
            }
            if (sel == 0)
            {
                idle_ticks++;
                if (idle_ticks >= 250) /* ~5s 保活心跳 */
                {
                    idle_ticks = 0;
                    if (!ws_send_masked(sock, 0x9, NULL, 0)) break;
                }
                continue;
            }

            idle_ticks = 0;
            uint8_t hdr[2];
            if (!recv_exact(sock, hdr, 2)) break;
            uint8_t opcode = hdr[0] & 0x0FU;
            bool masked = (hdr[1] & 0x80U) != 0U;
            uint32_t plen = hdr[1] & 0x7FU;
            if (plen == 126U)
            {
                uint8_t ext[2];
                if (!recv_exact(sock, ext, 2)) break;
                plen = ((uint32_t)ext[0] << 8) | ext[1];
            }
            else if (plen == 127U)
            {
                break; /* 不支持超大帧 */
            }
            uint8_t mkey[4] = {0};
            if (masked && !recv_exact(sock, mkey, 4)) break;
            if (plen > 256U) break;

            uint8_t payload[260];
            if (plen > 0 && !recv_exact(sock, payload, plen)) break;
            if (masked)
            {
                for (uint32_t i = 0; i < plen; i++) payload[i] ^= mkey[i & 3U];
            }

            if (opcode == 0x8U)
            {
                (void)ws_send_masked(sock, 0x8, NULL, 0);
                break;
            }
            if (opcode == 0x9U)
            {
                if (!ws_send_masked(sock, 0xA, payload, plen)) break;
                continue;
            }
            if (opcode == 0x1U && plen > 0)
            {
                app_uart_stm32_send_raw(payload, plen);
            }
        }

        close(sock);
        s_hub_online = false;
        app_car_state_lock();
        car_state_t *st = app_car_state_mut_locked();
        st->fleet_online = false;
        bool has_local = (st->ws_clients > 0) || st->ble_connected;
        bool is_remote = (st->mode == 1);
        app_car_state_unlock();

        /* 若在车队遥控中被断线且无本地接管，自动急停保护 */
        if (!has_local && is_remote)
        {
            app_uart_stm32_send_fmt("S\r\n");
        }
        ESP_LOGW(TAG, "Fleet Hub disconnected, retrying in 2s...");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

void app_fleet_client_init(void)
{
    s_cfg_mutex = xSemaphoreCreateMutex();
    s_tx_queue = xQueueCreate(20, sizeof(fleet_tx_item_t));
    load_cfg_from_nvs();
    apply_wifi_sta_config(&s_cfg);
    xTaskCreatePinnedToCore(fleet_client_task, "fleet_cli", 4096, NULL, 5, NULL, 0);
}
