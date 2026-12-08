/**
 * @file    app_car_state.c
 * @brief   线程安全共享小车状态实现
 */

#include "app_car_state.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

static SemaphoreHandle_t s_mutex = NULL;
static car_state_t       s_state;

void app_car_state_init(void)
{
    s_mutex = xSemaphoreCreateMutex();
    memset(&s_state, 0, sizeof(s_state));

    /* 与 STM32 默认值保持一致，等待首次 GET,PARAM 覆盖 */
    s_state.track_th = 100;
    s_state.track_pol = 0;
    s_state.track_diff = 1;
    s_state.track_speed_mms = 400;
    s_state.remote_max_mms = 700;
    s_state.remote_turn_mms = 450;
    s_state.pid_l[0] = 2.80f; s_state.pid_l[1] = 0.60f; s_state.pid_l[2] = 0.05f;
    s_state.pid_r[0] = 2.80f; s_state.pid_r[1] = 0.60f; s_state.pid_r[2] = 0.05f;
    s_state.pid_s[0] = 0.85f; s_state.pid_s[1] = 0.00f; s_state.pid_s[2] = 0.35f;
    s_state.tel_period_ms = 100;
    s_state.track_laps = 1;
    s_state.servo_pulse_us = 1500;
    s_state.servo_angle_deg = 0;
    s_state.servo_left_us = 1900;
    s_state.servo_center_us = 1500;
    s_state.servo_right_us = 1100;
    strncpy(s_state.wifi_ssid, "Reach_Car", sizeof(s_state.wifi_ssid) - 1);
    strncpy(s_state.wifi_pass, "12345678", sizeof(s_state.wifi_pass) - 1);
}

void app_car_state_lock(void)
{
    if (s_mutex != NULL)
    {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
    }
}

void app_car_state_unlock(void)
{
    if (s_mutex != NULL)
    {
        xSemaphoreGive(s_mutex);
    }
}

car_state_t *app_car_state_mut_locked(void)
{
    return &s_state;
}

void app_car_state_snapshot(car_state_t *out)
{
    if (out == NULL)
    {
        return;
    }
    app_car_state_lock();
    int64_t now = esp_timer_get_time();
    s_state.stm32_online = (s_state.stm32_last_rx_us > 0) && ((now - s_state.stm32_last_rx_us) < 2500000LL);
    *out = s_state;
    app_car_state_unlock();
}

void app_car_state_set_toast(const char *msg)
{
    if (msg == NULL)
    {
        return;
    }
    app_car_state_lock();
    strncpy(s_state.toast_msg, msg, sizeof(s_state.toast_msg) - 1);
    s_state.toast_msg[sizeof(s_state.toast_msg) - 1] = '\0';
    s_state.toast_seq++;
    app_car_state_unlock();
}
