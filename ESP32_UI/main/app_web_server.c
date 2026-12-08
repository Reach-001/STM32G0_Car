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
#include "bsp_display.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include <stdio.h>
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

static bool wifi_save_nvs_config(const char *ssid, const char *pass, char *err_buf, size_t err_sz);
static bool wifi_apply_ap_config(const char *ssid, const char *pass, char *err_buf, size_t err_sz);

static void ws_send_reply(httpd_req_t *req, const char *text)
{
    if (req == NULL || text == NULL) return;
    httpd_ws_frame_t resp;
    memset(&resp, 0, sizeof(resp));
    resp.type = HTTPD_WS_TYPE_TEXT;
    resp.payload = (uint8_t *)text;
    resp.len = strlen(text);
    (void)httpd_ws_send_frame(req, &resp);
}

static bool ws_try_handle_esp_cmd(httpd_req_t *req, const uint8_t *buf, size_t len)
{
    if (len < 4 || memcmp(buf, "ESP,", 4) != 0)
    {
        return false;
    }
    char cmd[260];
    if (len >= sizeof(cmd)) len = sizeof(cmd) - 1;
    memcpy(cmd, buf, len);
    cmd[len] = '\0';
    while (len > 0 && (cmd[len - 1] == '\r' || cmd[len - 1] == '\n'))
    {
        cmd[--len] = '\0';
    }

    if (strcmp(cmd, "ESP,WIFI,GET") == 0)
    {
        car_state_t st;
        app_car_state_snapshot(&st);
        char reply[128];
        snprintf(reply, sizeof(reply), "ESP,WIFI,%s,%s\r\n", st.wifi_ssid, st.wifi_pass);
        ws_send_reply(req, reply);
        return true;
    }

    if (strncmp(cmd, "ESP,WIFI,SET,", 13) == 0)
    {
        car_state_t st;
        app_car_state_snapshot(&st);
        if (st.stm32_online && st.mode != 0)
        {
            ws_send_reply(req, "ERR,WIFI,请先停车再修改热点\r\n");
            return true;
        }
        char *p_ssid = cmd + 13;
        char *comma = strchr(p_ssid, ',');
        if (comma == NULL)
        {
            ws_send_reply(req, "ERR,WIFI,格式错误\r\n");
            return true;
        }
        *comma = '\0';
        const char *p_pass = comma + 1;
        char err[48] = {0};
        if (!wifi_save_nvs_config(p_ssid, p_pass, err, sizeof(err)))
        {
            char reply[96];
            snprintf(reply, sizeof(reply), "ERR,WIFI,%s\r\n", err[0] ? err : "参数无效");
            ws_send_reply(req, reply);
            return true;
        }
        /* 先把确认帧发回网页再切换 SoftAP，避免热更新瞬间断链导致前端收不到应答 */
        char reply[64];
        snprintf(reply, sizeof(reply), "OK,WIFI,%.24s\r\n", p_ssid);
        ws_send_reply(req, reply);
        vTaskDelay(pdMS_TO_TICKS(150));
        if (wifi_apply_ap_config(p_ssid, p_pass, err, sizeof(err)))
        {
            app_car_state_set_toast("网页已更新热点并保存");
        }
        return true;
    }

    return false;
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
        if (!ws_try_handle_esp_cmd(req, buf, ws_pkt.len))
        {
            app_uart_stm32_send_raw(buf, ws_pkt.len);
        }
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

#define WIFI_NVS_NAMESPACE "wifi_cfg"

static uint8_t s_ap_channel = CAR_WIFI_AP_CHANNEL;

static bool is_valid_ascii_str(const char *s, size_t len)
{
    for (size_t i = 0; i < len; i++)
    {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20U || c > 0x7EU)
        {
            return false;
        }
    }
    return true;
}

static void wifi_load_nvs_config(char *ssid, size_t ssid_sz, char *pass, size_t pass_sz)
{
    strncpy(ssid, CAR_WIFI_AP_SSID, ssid_sz - 1);
    ssid[ssid_sz - 1] = '\0';
    strncpy(pass, CAR_WIFI_AP_PASS, pass_sz - 1);
    pass[pass_sz - 1] = '\0';

    nvs_handle_t h = 0;
    if (nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
    {
        return;
    }

    char tmp_ssid[33] = {0};
    size_t len = sizeof(tmp_ssid);
    if (nvs_get_str(h, "ssid", tmp_ssid, &len) == ESP_OK)
    {
        size_t slen = strlen(tmp_ssid);
        if (slen >= 1 && slen <= CAR_WIFI_SSID_MAX_LEN && is_valid_ascii_str(tmp_ssid, slen))
        {
            strncpy(ssid, tmp_ssid, ssid_sz - 1);
            ssid[ssid_sz - 1] = '\0';
        }
    }

    char tmp_pass[65] = {0};
    len = sizeof(tmp_pass);
    if (nvs_get_str(h, "pass", tmp_pass, &len) == ESP_OK)
    {
        size_t plen = strlen(tmp_pass);
        if ((plen == 0 || (plen >= 8 && plen <= CAR_WIFI_PASS_MAX_LEN)) && is_valid_ascii_str(tmp_pass, plen))
        {
            strncpy(pass, tmp_pass, pass_sz - 1);
            pass[pass_sz - 1] = '\0';
        }
    }

    nvs_close(h);
}

static void wifi_build_ap_cfg(wifi_config_t *ap_cfg, const char *ssid, const char *pass)
{
    memset(ap_cfg, 0, sizeof(*ap_cfg));
    size_t slen = strlen(ssid);
    size_t plen = strlen(pass);

    memcpy(ap_cfg->ap.ssid, ssid, slen);
    ap_cfg->ap.ssid_len = (uint8_t)slen;
    ap_cfg->ap.channel = s_ap_channel;
    ap_cfg->ap.max_connection = CAR_WIFI_AP_MAX_CONN;
    ap_cfg->ap.pmf_cfg.required = false;

    if (plen == 0)
    {
        ap_cfg->ap.authmode = WIFI_AUTH_OPEN;
    }
    else
    {
        memcpy(ap_cfg->ap.password, pass, plen);
        ap_cfg->ap.authmode = WIFI_AUTH_WPA2_PSK;
    }
}

static void wifi_sync_state(const char *ssid, const char *pass)
{
    app_car_state_lock();
    car_state_t *st = app_car_state_mut_locked();
    strncpy(st->wifi_ssid, ssid, sizeof(st->wifi_ssid) - 1);
    st->wifi_ssid[sizeof(st->wifi_ssid) - 1] = '\0';
    strncpy(st->wifi_pass, pass, sizeof(st->wifi_pass) - 1);
    st->wifi_pass[sizeof(st->wifi_pass) - 1] = '\0';
    app_car_state_unlock();
}

static bool wifi_save_nvs_config(const char *ssid, const char *pass, char *err_buf, size_t err_sz)
{
    if (ssid == NULL || pass == NULL)
    {
        if (err_buf && err_sz) snprintf(err_buf, err_sz, "参数无效");
        return false;
    }

    size_t slen = strlen(ssid);
    size_t plen = strlen(pass);
    if (slen < 1 || slen > CAR_WIFI_SSID_MAX_LEN || !is_valid_ascii_str(ssid, slen) || strchr(ssid, ',') != NULL)
    {
        if (err_buf && err_sz) snprintf(err_buf, err_sz, "名称需1-24位英文数字");
        return false;
    }
    if ((plen > 0 && plen < 8) || plen > CAR_WIFI_PASS_MAX_LEN || !is_valid_ascii_str(pass, plen) || strchr(pass, ',') != NULL)
    {
        if (err_buf && err_sz) snprintf(err_buf, err_sz, "密码需留空或8-24位");
        return false;
    }

    bsp_display_wait_flush_done();

    nvs_handle_t h = 0;
    esp_err_t ret = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK)
    {
        if (err_buf && err_sz) snprintf(err_buf, err_sz, "NVS保存失败");
        return false;
    }

    ret = nvs_set_str(h, "ssid", ssid);
    if (ret == ESP_OK) ret = nvs_set_str(h, "pass", pass);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    if (ret != ESP_OK)
    {
        if (err_buf && err_sz) snprintf(err_buf, err_sz, "写入NVS失败");
        return false;
    }
    return true;
}

static bool wifi_apply_ap_config(const char *ssid, const char *pass, char *err_buf, size_t err_sz)
{
    wifi_config_t ap_cfg;
    wifi_build_ap_cfg(&ap_cfg, ssid, pass);
    esp_err_t ret = esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(ret));
        if (err_buf && err_sz) snprintf(err_buf, err_sz, "应用热点失败");
        return false;
    }

    wifi_sync_state(ssid, pass);
    ESP_LOGI(TAG, "Updated SoftAP SSID='%s' (auth=%s, ch=%u)",
             ssid, pass[0] ? "WPA2" : "OPEN", (unsigned)s_ap_channel);
    return true;
}

bool app_web_server_set_ap_config(const char *ssid, const char *pass, char *err_buf, size_t err_sz)
{
    if (!wifi_save_nvs_config(ssid, pass, err_buf, err_sz))
    {
        return false;
    }
    return wifi_apply_ap_config(ssid, pass, err_buf, err_sz);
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

    /* 多车同场防同频干扰：按本机 MAC 自动分散到 1 / 6 / 11 信道 */
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP) == ESP_OK)
    {
        static const uint8_t chs[3] = { 1, 6, 11 };
        s_ap_channel = chs[mac[5] % 3U];
    }

    char ssid[33];
    char pass[65];
    wifi_load_nvs_config(ssid, sizeof(ssid), pass, sizeof(pass));
    wifi_sync_state(ssid, pass);

    wifi_config_t ap_cfg;
    wifi_build_ap_cfg(&ap_cfg, ssid, pass);

    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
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

    ESP_LOGI(TAG, "Wi-Fi SoftAP '%s' (pass '%s', ch %u) + HTTP/WS server @ http://192.168.4.1 ready",
             ssid, pass[0] ? pass : "<OPEN>", (unsigned)s_ap_channel);
}
