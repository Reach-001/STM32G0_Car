/**
 * @file    app_web_server.c
 * @brief   Wi-Fi SoftAP + 内置 Gzip 全平台网页 + WebSocket 双向实时桥接实现 (Core 0)
 *
 * 设计要点:
 *   - 热点 SSID: Reach_Car, 密码: 12345678, 访问地址: http://192.168.4.1
 *   - iPhone / iPad / 安卓 / 鸿蒙 / Mac / Windows 浏览器直连，无需安装任何 App。
 *   - WebSocket 发送走 httpd_queue_work() 异步派发，多线程调用零阻塞。
 *   - 全部 WebSocket 客户端断开且 BLE 未连接时，自动下发急停指令 S\r\n 保障安全。
 */

#include "app_web_server.h"
#include "app_car_state.h"
#include "app_fleet_client.h"
#include "app_uart_stm32.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "web_srv";

/* 嵌入编译进 Flash 的 Gzip 压缩上位机单页 */
extern const uint8_t web_ui_html_gz_start[] asm("_binary_web_ui_html_gz_start");
extern const uint8_t web_ui_html_gz_end[]   asm("_binary_web_ui_html_gz_end");

#define MAX_WS_CLIENTS 4

static httpd_handle_t    s_server = NULL;
static SemaphoreHandle_t s_ws_mutex = NULL;
static int               s_ws_fds[MAX_WS_CLIENTS];

static void ws_fds_init(void)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++)
    {
        s_ws_fds[i] = -1;
    }
}

static uint8_t ws_count_locked(void)
{
    uint8_t cnt = 0;
    for (int i = 0; i < MAX_WS_CLIENTS; i++)
    {
        if (s_ws_fds[i] >= 0) cnt++;
    }
    return cnt;
}

static void ws_add_fd(int fd)
{
    if (s_ws_mutex == NULL || fd < 0) return;
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    int empty = -1;
    for (int i = 0; i < MAX_WS_CLIENTS; i++)
    {
        if (s_ws_fds[i] == fd)
        {
            xSemaphoreGive(s_ws_mutex);
            return;
        }
        if (s_ws_fds[i] < 0 && empty < 0) empty = i;
    }
    if (empty >= 0) s_ws_fds[empty] = fd;
    uint8_t cnt = ws_count_locked();
    xSemaphoreGive(s_ws_mutex);

    app_car_state_lock();
    app_car_state_mut_locked()->ws_clients = cnt;
    app_car_state_unlock();
}

static void ws_remove_fd(int fd)
{
    if (s_ws_mutex == NULL || fd < 0) return;
    bool removed = false;
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++)
    {
        if (s_ws_fds[i] == fd)
        {
            s_ws_fds[i] = -1;
            removed = true;
        }
    }
    uint8_t cnt = ws_count_locked();
    xSemaphoreGive(s_ws_mutex);

    if (removed)
    {
        app_car_state_lock();
        car_state_t *st = app_car_state_mut_locked();
        st->ws_clients = cnt;
        bool ble_on = st->ble_connected;
        app_car_state_unlock();

        if (cnt == 0 && !ble_on)
        {
            /* 最后一个网页客户端断开且无 BLE 接管时，自动急停保护 */
            app_uart_stm32_send_fmt("S\r\n");
        }
    }
}

/* HTTP GET /: 返回 Gzip 压缩的全平台控制台网页 */
static esp_err_t index_get_handler(httpd_req_t *req)
{
    const size_t gz_len = (size_t)(web_ui_html_gz_end - web_ui_html_gz_start);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)web_ui_html_gz_start, (ssize_t)gz_len);
}

/* 任意未匹配路径重定向回主页，方便手机 Captive Portal 或输错路径直接打开 */
static esp_err_t http_404_redirect_handler(httpd_req_t *req, httpd_err_code_t err)
{
    (void)err;
    httpd_resp_set_status(req, "302 Temporary Redirect");
    httpd_resp_set_hdr(req, "Location", "/");
    return httpd_resp_send(req, NULL, 0);
}

/* WebSocket /ws 处理：接收来自浏览器（手机/平板/电脑）的控制与调参指令 */
static esp_err_t ws_handler(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET)
    {
        ws_add_fd(fd);
        ESP_LOGI(TAG, "WS client connected (fd=%d)", fd);
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(ws_pkt));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;

    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK)
    {
        ws_remove_fd(fd);
        return ret;
    }

    if (ws_pkt.len == 0)
    {
        return ESP_OK;
    }

    if (ws_pkt.len > 256)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t buf[260];
    ws_pkt.payload = buf;
    ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
    if (ret != ESP_OK)
    {
        ws_remove_fd(fd);
        return ret;
    }

    if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE)
    {
        ws_remove_fd(fd);
        return ESP_OK;
    }

    if (ws_pkt.type == HTTPD_WS_TYPE_TEXT || ws_pkt.type == HTTPD_WS_TYPE_BINARY)
    {
        ws_add_fd(fd);
        app_uart_stm32_send_raw(buf, ws_pkt.len);
        app_car_state_lock();
        app_car_state_mut_locked()->ws_rx_cnt++;
        app_car_state_unlock();
    }
    return ESP_OK;
}

static void ws_close_cb(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    ws_remove_fd(sockfd);
}

typedef struct
{
    size_t len;
    char   data[192];
} ws_bcast_msg_t;

static void ws_bcast_work_cb(void *arg)
{
    ws_bcast_msg_t *msg = (ws_bcast_msg_t *)arg;
    if (msg == NULL) return;

    if (s_server == NULL || s_ws_mutex == NULL)
    {
        free(msg);
        return;
    }

    int fds[MAX_WS_CLIENTS];
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    memcpy(fds, s_ws_fds, sizeof(fds));
    xSemaphoreGive(s_ws_mutex);

    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)msg->data;
    frame.len = msg->len;

    for (int i = 0; i < MAX_WS_CLIENTS; i++)
    {
        if (fds[i] >= 0)
        {
            if (httpd_ws_send_frame_async(s_server, fds[i], &frame) != ESP_OK)
            {
                ws_remove_fd(fds[i]);
            }
        }
    }
    free(msg);
}

void app_web_server_broadcast_text(const char *text)
{
    if (text == NULL || s_server == NULL || s_ws_mutex == NULL) return;

    /* 无客户端在线时零分配直接返回 */
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    uint8_t cnt = ws_count_locked();
    xSemaphoreGive(s_ws_mutex);
    if (cnt == 0) return;

    size_t len = strlen(text);
    if (len == 0) return;
    if (len >= sizeof(((ws_bcast_msg_t *)0)->data))
    {
        len = sizeof(((ws_bcast_msg_t *)0)->data) - 1;
    }

    ws_bcast_msg_t *msg = (ws_bcast_msg_t *)malloc(sizeof(ws_bcast_msg_t));
    if (msg == NULL) return;
    msg->len = len;
    memcpy(msg->data, text, len);
    msg->data[len] = '\0';

    if (httpd_queue_work(s_server, ws_bcast_work_cb, msg) != ESP_OK)
    {
        free(msg);
    }
}

/* 简易 URL-Form 解码工具，用于 POST /api/fleet 车队配网 */
static void url_decode(const char *src, char *dst, size_t dst_sz)
{
    size_t di = 0;
    for (size_t i = 0; src[i] != '\0' && di + 1 < dst_sz; i++)
    {
        if (src[i] == '+')
        {
            dst[di++] = ' ';
        }
        else if (src[i] == '%' && isxdigit((unsigned char)src[i + 1]) && isxdigit((unsigned char)src[i + 2]))
        {
            char hex[3] = { src[i + 1], src[i + 2], '\0' };
            dst[di++] = (char)strtol(hex, NULL, 16);
            i += 2;
        }
        else
        {
            dst[di++] = src[i];
        }
    }
    dst[di] = '\0';
}

static bool form_get_field(const char *body, const char *key, char *out, size_t out_sz)
{
    size_t klen = strlen(key);
    const char *p = body;
    while (p != NULL && *p != '\0')
    {
        if (strncmp(p, key, klen) == 0 && p[klen] == '=')
        {
            const char *val = p + klen + 1;
            const char *amp = strchr(val, '&');
            size_t vlen = (amp != NULL) ? (size_t)(amp - val) : strlen(val);
            char raw[128];
            if (vlen >= sizeof(raw)) vlen = sizeof(raw) - 1;
            memcpy(raw, val, vlen);
            raw[vlen] = '\0';
            url_decode(raw, out, out_sz);
            return true;
        }
        const char *amp = strchr(p, '&');
        p = (amp != NULL) ? (amp + 1) : NULL;
    }
    return false;
}

static esp_err_t api_fleet_get_handler(httpd_req_t *req)
{
    fleet_cfg_t cfg;
    car_state_t st;
    app_fleet_client_get_cfg(&cfg);
    app_car_state_snapshot(&st);

    char resp[320];
    snprintf(resp, sizeof(resp),
             "{\"car_id\":\"%s\",\"sta_ssid\":\"%s\",\"hub_host\":\"%s\","
             "\"hub_port\":%u,\"enabled\":%s,\"sta_ip\":\"%s\",\"hub_online\":%s}",
             cfg.car_id, cfg.sta_ssid, cfg.hub_host,
             (unsigned)cfg.hub_port, cfg.enabled ? "true" : "false",
             st.sta_ip, st.fleet_online ? "true" : "false");

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_fleet_post_handler(httpd_req_t *req)
{
    if (req->content_len <= 0 || req->content_len > 384)
    {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad body");
    }
    char body[388];
    int n = httpd_req_recv(req, body, (size_t)req->content_len);
    if (n <= 0)
    {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "recv fail");
    }
    body[n] = '\0';

    fleet_cfg_t cfg;
    app_fleet_client_get_cfg(&cfg);
    char tmp[65];
    bool update_pass = false;

    if (form_get_field(body, "car_id", tmp, sizeof(tmp)) && tmp[0] != '\0')
    {
        strncpy(cfg.car_id, tmp, sizeof(cfg.car_id) - 1);
    }
    if (form_get_field(body, "sta_ssid", tmp, sizeof(tmp)))
    {
        strncpy(cfg.sta_ssid, tmp, sizeof(cfg.sta_ssid) - 1);
    }
    if (form_get_field(body, "sta_pass", tmp, sizeof(tmp)) && tmp[0] != '\0')
    {
        strncpy(cfg.sta_pass, tmp, sizeof(cfg.sta_pass) - 1);
        update_pass = true;
    }
    if (form_get_field(body, "hub_host", tmp, sizeof(tmp)))
    {
        strncpy(cfg.hub_host, tmp, sizeof(cfg.hub_host) - 1);
    }
    if (form_get_field(body, "hub_port", tmp, sizeof(tmp)))
    {
        int p = atoi(tmp);
        if (p > 0 && p <= 65535) cfg.hub_port = (uint16_t)p;
    }
    if (form_get_field(body, "enabled", tmp, sizeof(tmp)))
    {
        cfg.enabled = (tmp[0] == '1' || tmp[0] == 't');
    }

    app_fleet_client_save_and_apply(&cfg, update_pass);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT)
    {
        if (id == WIFI_EVENT_AP_STACONNECTED)
        {
            wifi_sta_list_t sta_list;
            if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK)
            {
                app_car_state_lock();
                app_car_state_mut_locked()->wifi_sta_cnt = (uint8_t)sta_list.num;
                app_car_state_unlock();
            }
        }
        else if (id == WIFI_EVENT_AP_STADISCONNECTED)
        {
            wifi_sta_list_t sta_list;
            uint8_t n = 0;
            if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK)
            {
                n = (uint8_t)sta_list.num;
            }
            app_car_state_lock();
            app_car_state_mut_locked()->wifi_sta_cnt = n;
            app_car_state_unlock();
        }
        else if (id == WIFI_EVENT_STA_DISCONNECTED)
        {
            app_fleet_client_on_sta_lost_ip();
            fleet_cfg_t cfg;
            app_fleet_client_get_cfg(&cfg);
            if (cfg.enabled && cfg.sta_ssid[0] != '\0')
            {
                (void)esp_wifi_connect();
            }
        }
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        char ipbuf[16];
        snprintf(ipbuf, sizeof(ipbuf), IPSTR, IP2STR(&ev->ip_info.ip));
        ESP_LOGI(TAG, "STA connected to router, IP=%s", ipbuf);
        app_fleet_client_on_sta_got_ip(ipbuf);
    }
}

void app_web_server_init(void)
{
    s_ws_mutex = xSemaphoreCreateMutex();
    ws_fds_init();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = CAR_WIFI_AP_SSID,
            .ssid_len = strlen(CAR_WIFI_AP_SSID),
            .channel = CAR_WIFI_AP_CHANNEL,
            .password = CAR_WIFI_AP_PASS,
            .max_connection = CAR_WIFI_AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .required = false },
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 启动车队客户端（若 NVS 中已配路由器，会自动切换为 APSTA 连路由并接入 Fleet_Hub） */
    app_fleet_client_init();

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.core_id = 0;
    hcfg.stack_size = 6144;
    hcfg.max_open_sockets = 6;
    hcfg.lru_purge_enable = true;
    hcfg.close_fn = ws_close_cb;

    ESP_ERROR_CHECK(httpd_start(&s_server, &hcfg));

    static const httpd_uri_t uri_index = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_get_handler,
        .user_ctx = NULL,
    };
    static const httpd_uri_t uri_ws = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .user_ctx = NULL,
        .is_websocket = true,
    };
    static const httpd_uri_t uri_fleet_get = {
        .uri = "/api/fleet",
        .method = HTTP_GET,
        .handler = api_fleet_get_handler,
        .user_ctx = NULL,
    };
    static const httpd_uri_t uri_fleet_post = {
        .uri = "/api/fleet",
        .method = HTTP_POST,
        .handler = api_fleet_post_handler,
        .user_ctx = NULL,
    };

    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &uri_index));
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &uri_ws));
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &uri_fleet_get));
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &uri_fleet_post));
    ESP_ERROR_CHECK(httpd_register_err_handler(s_server, HTTPD_404_NOT_FOUND, http_404_redirect_handler));

    ESP_LOGI(TAG, "Wi-Fi SoftAP '%s' (pass '%s') + HTTP/WS/Fleet API @ http://192.168.4.1 ready",
             CAR_WIFI_AP_SSID, CAR_WIFI_AP_PASS);
}
