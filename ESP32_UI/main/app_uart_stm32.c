/**
 * @file    app_uart_stm32.c
 * @brief   UART0 <-> STM32 协议解析与异步发送实现 (运行于 Core 0)
 */

#include "app_uart_stm32.h"
#include "app_ble_bridge.h"
#include "app_car_state.h"
#include "app_web_server.h"
#include "board_pins.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "uart_stm32";
static SemaphoreHandle_t s_tx_mutex = NULL;

void app_uart_stm32_send_raw(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0 || s_tx_mutex == NULL)
    {
        return;
    }
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    uart_write_bytes(STM32_UART_PORT, (const char *)data, len);
    xSemaphoreGive(s_tx_mutex);
}

void app_uart_stm32_send_fmt(const char *fmt, ...)
{
    char buf[128];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0)
    {
        size_t len = (size_t)((n < (int)sizeof(buf)) ? n : (int)(sizeof(buf) - 1));
        app_uart_stm32_send_raw((const uint8_t *)buf, len);
    }
}

static void parse_stm32_line(const char *line)
{
    int64_t now_us = esp_timer_get_time();

    if (strncmp(line, "SAFE,", 5) == 0)
    {
        unsigned locked = 0, cal = 0, reason = 0, lap_done = 0, lap_target = 0;
        unsigned long run_ms = 0, last_lap_ms = 0;
        int cnt = sscanf(line + 5, "%u,%u,%u,%u,%u,%lu,%lu",
                         &locked, &cal, &reason, &lap_done, &lap_target, &run_ms, &last_lap_ms);
        if (cnt >= 3)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            st->safety_known = true;
            st->estop_locked = locked != 0;
            st->cal_state = (uint8_t)cal;
            st->stop_reason = (uint8_t)reason;
            if (cnt >= 5)
            {
                st->track_lap_done = (uint8_t)lap_done;
                if (now_us - st->track_laps_edit_us >= 350000LL)
                {
                    st->track_laps = (uint8_t)lap_target;
                }
            }
            if (cnt >= 7)
            {
                st->track_run_ms = (uint32_t)run_ms;
                st->track_last_lap_ms = (uint32_t)last_lap_ms;
            }
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "STAT,", 5) == 0)
    {
        unsigned mode, bat_mv, bat_pct, bat_low, mos, lost;
        int vl, vr, tl, tr, err;
        if (sscanf(line + 5, "%u,%u,%u,%u,%d,%d,%d,%d,%d,%u,%u",
                   &mode, &bat_mv, &bat_pct, &bat_low,
                   &vl, &vr, &tl, &tr, &err, &mos, &lost) == 11)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            st->stat_last_rx_us = now_us;
            st->mode = (uint8_t)mode;
            st->bat_mv = (uint16_t)bat_mv;
            st->bat_pct = (uint8_t)bat_pct;
            st->bat_low = (bat_low != 0);
            st->vl_mms = (int16_t)vl;
            st->vr_mms = (int16_t)vr;
            st->tl_mms = (int16_t)tl;
            st->tr_mms = (int16_t)tr;
            st->track_err = (int16_t)err;
            st->mos_active = (mos != 0);
            st->track_lost = (lost != 0);
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "TRK,", 4) == 0)
    {
        unsigned r[8], mask, th, pol, diff;
        int err;
        if (sscanf(line + 4, "%u,%u,%u,%u,%u,%u,%u,%u,%X,%d,%u,%u,%u",
                   &r[0], &r[1], &r[2], &r[3], &r[4], &r[5], &r[6], &r[7],
                   &mask, &err, &th, &pol, &diff) == 13)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            for (int i = 0; i < 8; i++)
            {
                st->track_raw[i] = (uint8_t)r[i];
            }
            st->track_mask = (uint8_t)mask;
            st->track_err = (int16_t)err;
            st->track_th = (uint8_t)th;
            st->track_pol = (uint8_t)pol;
            st->track_diff = (uint8_t)diff;
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "ENV,", 4) == 0)
    {
        unsigned e[8];
        if (sscanf(line + 4, "%u,%u,%u,%u,%u,%u,%u,%u",
                   &e[0], &e[1], &e[2], &e[3], &e[4], &e[5], &e[6], &e[7]) == 8)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            for (int i = 0; i < 8; i++)
            {
                st->track_env[i] = (uint8_t)e[i];
            }
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "SRV,", 4) == 0)
    {
        unsigned cur_us, l_us, c_us, r_us;
        int ang;
        if (sscanf(line + 4, "%u,%d,%u,%u,%u", &cur_us, &ang, &l_us, &c_us, &r_us) == 5)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            st->servo_pulse_us = (uint16_t)cur_us;
            st->servo_angle_deg = (int16_t)ang;
            st->servo_left_us = (uint16_t)l_us;
            st->servo_center_us = (uint16_t)c_us;
            st->servo_right_us = (uint16_t)r_us;
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "PARAM,SPD,", 10) == 0)
    {
        int trk_v, rem_v, trn_v;
        if (sscanf(line + 10, "%d,%d,%d", &trk_v, &rem_v, &trn_v) == 3)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            st->track_speed_mms = (int16_t)trk_v;
            st->remote_max_mms = (int16_t)rem_v;
            st->remote_turn_mms = (int16_t)trn_v;
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "PARAM,PID,", 10) == 0)
    {
        char tag = 0;
        float kp = 0, ki = 0, kd = 0;
        if (sscanf(line + 10, "%c,%f,%f,%f", &tag, &kp, &ki, &kd) == 4)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            float *dst = (tag == 'L') ? st->pid_l : (tag == 'R') ? st->pid_r : (tag == 'S') ? st->pid_s : NULL;
            if (dst != NULL)
            {
                dst[0] = kp;
                dst[1] = ki;
                dst[2] = kd;
            }
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
        }
        return;
    }

    if (strncmp(line, "PARAM,TRK,", 10) == 0)
    {
        unsigned th = 0, pol = 0, diff = 0, manual_mos = 0, tel_ms = 0, laps = 1;
        int cnt = sscanf(line + 10, "%u,%u,%u,%u,%u,%u", &th, &pol, &diff, &manual_mos, &tel_ms, &laps);
        if (cnt >= 5)
        {
            app_car_state_lock();
            car_state_t *st = app_car_state_mut_locked();
            st->track_th = (uint8_t)th;
            st->track_pol = (uint8_t)pol;
            st->track_diff = (uint8_t)diff;
            st->manual_mos = (manual_mos != 0);
            st->tel_period_ms = (uint16_t)tel_ms;
            if (cnt >= 6)
            {
                st->track_laps = (uint8_t)laps;
            }
            st->stm32_last_rx_us = now_us;
            app_car_state_unlock();
            app_car_state_set_toast("参数已同步");
        }
        return;
    }

    if (strcmp(line, "PONG") == 0)
    {
        app_car_state_lock();
        app_car_state_mut_locked()->stm32_last_rx_us = now_us;
        app_car_state_unlock();
        app_car_state_set_toast("主控连接正常");
        app_ble_bridge_notify_text("PONG\r\n");
        return;
    }

    if (strncmp(line, "OK,", 3) == 0 || strncmp(line, "ERR,", 4) == 0)
    {
        app_car_state_lock();
        car_state_t *st = app_car_state_mut_locked();
        st->stm32_last_rx_us = now_us;

        if (strcmp(line, "OK,CAL,ENV") == 0)
        {
            st->env_cal_active = false;
            st->cal_white_ok = false;
            st->cal_black_ok = false;
            app_car_state_unlock();
            app_car_state_set_toast("环境光校准完成");
        }
        else if (strncmp(line, "OK,CAL,W,", 9) == 0)
        {
            unsigned wv = 0;
            if (sscanf(line + 9, "%u", &wv) == 1)
            {
                st->cal_white_ok = true;
                st->cal_white_val = (uint8_t)wv;
            }
            app_car_state_unlock();
            char tmsg[32];
            snprintf(tmsg, sizeof(tmsg), "白底已记录:%u", wv);
            app_car_state_set_toast(tmsg);
        }
        else if (strncmp(line, "OK,CAL,B,", 9) == 0)
        {
            unsigned bv = 0;
            if (sscanf(line + 9, "%u", &bv) == 1)
            {
                st->cal_black_ok = true;
                st->cal_black_val = (uint8_t)bv;
            }
            app_car_state_unlock();
            char tmsg[32];
            snprintf(tmsg, sizeof(tmsg), "黑底已记录:%u", bv);
            app_car_state_set_toast(tmsg);
        }
        else if (strncmp(line, "OK,CAL,TH,", 10) == 0)
        {
            unsigned th = 0, mn = 0, mx = 0;
            if (sscanf(line + 10, "%u,%u,%u", &th, &mn, &mx) == 3)
            {
                st->track_th = (uint8_t)th;
            }
            app_car_state_unlock();
            char tmsg[32];
            snprintf(tmsg, sizeof(tmsg), "阈值已自动设为:%u", th);
            app_car_state_set_toast(tmsg);
        }
        else if (strcmp(line, "ERR,CAL,TH") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("黑白差值太小请重采");
        }
        else if (strcmp(line, "ERR,CAL,ENV") == 0 ||
                 strcmp(line, "ERR,CAL,W") == 0 ||
                 strcmp(line, "ERR,CAL,B") == 0)
        {
            st->env_cal_active = false;
            app_car_state_unlock();
            app_car_state_set_toast("循迹传感器未就绪");
        }
        else if (strcmp(line, "OK,CAL,CLR") == 0)
        {
            st->env_cal_active = false;
            st->cal_white_ok = false;
            st->cal_black_ok = false;
            app_car_state_unlock();
            app_car_state_set_toast("环境底噪已清零");
        }
        else if (strcmp(line, "OK,SRV,CAL,L") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("已设为左限位");
        }
        else if (strcmp(line, "OK,SRV,CAL,C") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("已设为中位");
        }
        else if (strcmp(line, "OK,SRV,CAL,R") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("已设为右限位");
        }
        else if (strcmp(line, "OK,SRV,OFF") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("舵机已释放");
        }
        else if (strcmp(line, "OK,SAVE") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("已保存至Flash");
        }
        else if (strcmp(line, "OK,RESET") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("控制参数已恢复，未保存");
        }
        else if (strcmp(line, "OK,ARM") == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast("急停已解除，保持停止");
        }
        else if (strcmp(line, "ERR,LOCKED") == 0 || strcmp(line, "ERR,STOP_FIRST") == 0 ||
                 strcmp(line, "ERR,BUSY") == 0 || strcmp(line, "ERR,SRV,CAL") == 0)
        {
            app_car_state_unlock();
            const char *msg = strcmp(line, "ERR,LOCKED") == 0 ? "请先解除急停" :
                              strcmp(line, "ERR,SRV,CAL") == 0 ? "限位无效，请重新校准" : "请先停车或等待校准完成";
            app_car_state_set_toast(msg);
        }
        else if (strncmp(line, "ERR,", 4) == 0)
        {
            app_car_state_unlock();
            app_car_state_set_toast(line);
        }
        else
        {
            app_car_state_unlock();
        }

        char fwd[64];
        snprintf(fwd, sizeof(fwd), "%s\r\n", line);
        app_ble_bridge_notify_text(fwd);
    }
}

/* 常驻任务不能返回；帧级提前返回仅放在解析函数中。 */
static void __attribute__((noreturn)) uart_stm32_task(void *arg)
{
    (void)arg;
    uint8_t rx_chunk[128];
    char line[160];
    size_t line_len = 0;
    bool line_overflow = false;

    /* 启动后延迟 300ms 请求一次 STM32 参数同步 */
    vTaskDelay(pdMS_TO_TICKS(300));
    app_uart_stm32_send_fmt("GET,PARAM\r\n");
    app_uart_stm32_send_fmt("GET,STAT\r\n");

    int64_t last_status_query_us = 0;
    int64_t last_ble_stat_us = 0;
    int64_t last_ble_trk_us = 0;
    int64_t last_ble_safe_us = 0;
    char last_ble_safe[sizeof(line)] = "";

    while (1)
    {
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_status_query_us >= 1000000LL)
        {
            last_status_query_us = now_us;
            app_uart_stm32_send_fmt("GET,STAT\r\n");
        }
        int n = uart_read_bytes(STM32_UART_PORT, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++)
        {
            uint8_t c = rx_chunk[i];
            if (c == '\r' || c == '\n')
            {
                if (line_len > 0 && !line_overflow)
                {
                    line[line_len] = '\0';
                    parse_stm32_line(line);

                    char fwd[168];
                    snprintf(fwd, sizeof(fwd), "%s\r\n", line);

                    /* Wi-Fi WebSocket 带宽充裕：全速转发全部遥测与应答帧，波形和循迹条丝滑实时 */
                    app_web_server_broadcast_text(fwd);

                    /* BLE 侧：配置/校准帧实时透传，高频 STAT/TRK 节流至 2Hz 防拥塞 */
                    if (strncmp(line, "STAT,", 5) == 0)
                    {
                        int64_t now = esp_timer_get_time();
                        if ((now - last_ble_stat_us) >= 500000LL)
                        {
                            last_ble_stat_us = now;
                            app_ble_bridge_notify_text(fwd);
                        }
                    }
                    else if (strncmp(line, "TRK,", 4) == 0)
                    {
                        int64_t now = esp_timer_get_time();
                        if ((now - last_ble_trk_us) >= 500000LL)
                        {
                            last_ble_trk_us = now;
                            app_ble_bridge_notify_text(fwd);
                        }
                    }
                    else if (strncmp(line, "SAFE,", 5) == 0)
                    {
                        int64_t now = esp_timer_get_time();
                        /* 仅前 5 字段（安全/圈数状态）变化立即推送，纯计时变化按 2Hz 节流防 BLE 拥塞 */
                        char key[36];
                        unsigned a = 0, b = 0, c = 0, d = 0, e = 0;
                        int n5 = sscanf(line + 5, "%u,%u,%u,%u,%u", &a, &b, &c, &d, &e);
                        snprintf(key, sizeof(key), "%d:%u,%u,%u,%u,%u", n5, a, b, c, d, e);
                        if (strcmp(last_ble_safe, key) != 0 || now - last_ble_safe_us >= 500000LL)
                        {
                            snprintf(last_ble_safe, sizeof(last_ble_safe), "%s", key);
                            last_ble_safe_us = now;
                            app_ble_bridge_notify_text(fwd);
                        }
                    }
                    else if (strncmp(line, "ENV,", 4) == 0 ||
                             strncmp(line, "SRV,", 4) == 0 ||
                             strncmp(line, "PARAM,", 6) == 0)
                    {
                        app_ble_bridge_notify_text(fwd);
                    }
                }
                line_len = 0;
                line_overflow = false;
            }
            else if (c >= 0x20 && c <= 0x7E)
            {
                if (!line_overflow)
                {
                    if (line_len < sizeof(line) - 1)
                    {
                        line[line_len++] = (char)c;
                    }
                    else
                    {
                        /* 丢弃超长整行直到换行符，防止截断碎片被误当新帧解析 */
                        line_overflow = true;
                        line_len = 0;
                    }
                }
            }
        }
    }
}

void app_uart_stm32_init(void)
{
    s_tx_mutex = xSemaphoreCreateMutex();

    uart_config_t cfg = {
        .baud_rate = STM32_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(STM32_UART_PORT, 1024, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(STM32_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(STM32_UART_PORT,
                                 STM32_UART_TX_PIN,
                                 STM32_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    xTaskCreatePinnedToCore(uart_stm32_task, "uart_stm32", 4096, NULL, 6, NULL, 0);
    ESP_LOGI(TAG, "UART0 (P2 TX=%d RX=%d) @ %d bps ready", STM32_UART_TX_PIN, STM32_UART_RX_PIN, STM32_UART_BAUD);
}
