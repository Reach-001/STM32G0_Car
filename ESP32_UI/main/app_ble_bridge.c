/**
 * @file    app_ble_bridge.c
 * @brief   NimBLE GATT Server 实现（运行于 Core 0，断连自动给 STM32 发送 S 刹停）
 */

#include "app_ble_bridge.h"
#include "app_car_state.h"
#include "app_uart_stm32.h"
#include "board_pins.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>

static const char *TAG = "ble_bridge";

static uint8_t           s_own_addr_type = 0;
static uint16_t          s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t          s_notify_val_handle = 0;
static bool              s_notify_enabled = false;
static char              s_last_notify[64] = "READY\r\n";
static SemaphoreHandle_t s_ble_mutex = NULL;

static const ble_uuid16_t s_svc_uuid    = BLE_UUID16_INIT(BLE_SVC_UUID16);
static const ble_uuid16_t s_notify_uuid = BLE_UUID16_INIT(BLE_CHR_NOTIFY_UUID16);
static const ble_uuid16_t s_write_uuid  = BLE_UUID16_INIT(BLE_CHR_WRITE_UUID16);

static void ble_advertise(void);

static int gatt_chr_access_cb(uint16_t conn_handle,
                              uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt,
                              void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    uint16_t uuid16 = ble_uuid_u16(ctxt->chr->uuid);

    if (uuid16 == BLE_CHR_NOTIFY_UUID16 && ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
    {
        char copy[sizeof(s_last_notify)];
        if (s_ble_mutex != NULL) xSemaphoreTake(s_ble_mutex, portMAX_DELAY);
        strncpy(copy, s_last_notify, sizeof(copy) - 1);
        copy[sizeof(copy) - 1] = '\0';
        if (s_ble_mutex != NULL) xSemaphoreGive(s_ble_mutex);

        return os_mbuf_append(ctxt->om, copy, (uint16_t)strlen(copy)) == 0
                   ? 0
                   : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    if (uuid16 == BLE_CHR_WRITE_UUID16 && ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        uint8_t buf[128];
        uint16_t out_len = 0;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &out_len);
        if (rc == 0 && out_len > 0)
        {
            /* 透传至 STM32 USART3 */
            app_uart_stm32_send_raw(buf, out_len);

            app_car_state_lock();
            app_car_state_mut_locked()->ble_rx_cnt++;
            app_car_state_unlock();
        }
        return 0;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_notify_uuid.u,
                .access_cb = gatt_chr_access_cb,
                .val_handle = &s_notify_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = &s_write_uuid.u,
                .access_cb = gatt_chr_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            { 0 },
        },
    },
    { 0 },
};

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0)
            {
                if (s_ble_mutex != NULL) xSemaphoreTake(s_ble_mutex, portMAX_DELAY);
                s_conn_handle = event->connect.conn_handle;
                s_notify_enabled = false;
                if (s_ble_mutex != NULL) xSemaphoreGive(s_ble_mutex);

                app_car_state_lock();
                app_car_state_mut_locked()->ble_connected = true;
                app_car_state_unlock();
                app_car_state_set_toast("蓝牙已连接");
                ESP_LOGI(TAG, "BLE client connected (handle=%u)", event->connect.conn_handle);
            }
            else
            {
                ble_advertise();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE client disconnected");
            if (s_ble_mutex != NULL) xSemaphoreTake(s_ble_mutex, portMAX_DELAY);
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_notify_enabled = false;
            if (s_ble_mutex != NULL) xSemaphoreGive(s_ble_mutex);

            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            st->ble_connected = false;
            bool has_ws = (st->ws_clients > 0);
            uint8_t mode = st->mode;
            app_car_state_unlock();

            if (!has_ws && mode == 1)
            {
                /* 安全保护：遥控模式下无网页接管且蓝牙断开瞬间立即刹停（不打断自动巡线） */
                app_uart_stm32_send_fmt("S\r\n");
                app_car_state_set_toast("蓝牙断开已急停");
            }
            else
            {
                app_car_state_set_toast("蓝牙已断开");
            }
            ble_advertise();
            break;

        case BLE_GAP_EVENT_SUBSCRIBE:
            if (event->subscribe.attr_handle == s_notify_val_handle)
            {
                if (s_ble_mutex != NULL) xSemaphoreTake(s_ble_mutex, portMAX_DELAY);
                s_notify_enabled = (event->subscribe.cur_notify != 0);
                if (s_ble_mutex != NULL) xSemaphoreGive(s_ble_mutex);
            }
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            ble_advertise();
            break;

        default:
            break;
    }
    return 0;
}

static void ble_advertise(void)
{
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)BLE_DEVICE_NAME;
    fields.name_len = (uint8_t)strlen(BLE_DEVICE_NAME);
    fields.name_is_complete = 1;
    fields.uuids16 = (ble_uuid16_t *)&s_svc_uuid;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_gap_adv_set_fields failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, ble_gap_event_cb, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_gap_adv_start failed: %d", rc);
    }
}

static void ble_on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed: %d", rc);
        return;
    }
    ble_advertise();
    ESP_LOGI(TAG, "BLE advertising as '%s' (FFF0/FFF1/FFF2)", BLE_DEVICE_NAME);
}

static void nimble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void app_ble_bridge_init(void)
{
    s_ble_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(s_gatt_svcs));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(s_gatt_svcs));
    ESP_ERROR_CHECK(ble_svc_gap_device_name_set(BLE_DEVICE_NAME));

    nimble_port_freertos_init(nimble_host_task);
}

void app_ble_bridge_notify_text(const char *text)
{
    if (text == NULL)
    {
        return;
    }

    uint16_t conn_handle;
    uint16_t val_handle;
    bool notify_enabled;

    if (s_ble_mutex != NULL) xSemaphoreTake(s_ble_mutex, portMAX_DELAY);
    strncpy(s_last_notify, text, sizeof(s_last_notify) - 1);
    s_last_notify[sizeof(s_last_notify) - 1] = '\0';
    conn_handle = s_conn_handle;
    val_handle = s_notify_val_handle;
    notify_enabled = s_notify_enabled;
    if (s_ble_mutex != NULL) xSemaphoreGive(s_ble_mutex);

    if (conn_handle == BLE_HS_CONN_HANDLE_NONE || !notify_enabled || val_handle == 0)
    {
        return;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(text, (uint16_t)strlen(text));
    if (om == NULL)
    {
        return;
    }

    if (ble_gatts_notify_custom(conn_handle, val_handle, om) == 0)
    {
        app_car_state_lock();
        app_car_state_mut_locked()->ble_tx_cnt++;
        app_car_state_unlock();
    }
}
