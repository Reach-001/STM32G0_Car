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
#include "app_uart_stm32.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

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
        uint8_t mode = st->mode;
        app_car_state_unlock();

        if (cnt == 0 && !ble_on && mode == 1)
        {
            /* 最后一个网页客户端断开且处于遥控模式、无 BLE 接管时，自动急停保护（不打断自动巡线） */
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
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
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

    if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE)
    {
        if (ws_pkt.len > 0 && ws_pkt.len <= 256)
        {
            uint8_t discard[260];
            ws_pkt.payload = discard;
            (void)httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        }
        ws_remove_fd(fd);
        return ESP_OK;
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
    /* 自定义 close_fn 会替代 httpd 默认的 close()，必须手动关闭防止 socket fd 泄漏 */
    if (sockfd >= 0)
    {
        close(sockfd);
    }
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

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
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
}

void app_web_server_init(void)
{
    s_ws_mutex = xSemaphoreCreateMutex();
    ws_fds_init();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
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

    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &uri_index));
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &uri_ws));
    ESP_ERROR_CHECK(httpd_register_err_handler(s_server, HTTPD_404_NOT_FOUND, http_404_redirect_handler));

    ESP_LOGI(TAG, "Wi-Fi SoftAP '%s' (pass '%s') + HTTP/WS server @ http://192.168.4.1 ready",
             CAR_WIFI_AP_SSID, CAR_WIFI_AP_PASS);
}
