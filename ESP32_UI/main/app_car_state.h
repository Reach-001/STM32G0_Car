/**
 * @file    app_car_state.h
 * @brief   Core 0 (UART/BLE) 与 Core 1 (LVGL UI) 之间的线程安全共享小车状态
 */

#ifndef APP_CAR_STATE_H
#define APP_CAR_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    /* STAT 实时遥测 */
    bool     estop_locked;
    bool     safety_known;
    uint8_t  cal_state;
    uint8_t  stop_reason;
    uint8_t  track_lap_done;
    uint32_t track_run_ms;
    uint32_t track_last_lap_ms;
    int64_t  stat_last_rx_us;
    uint8_t  mode;                  /* 0=IDLE, 1=REMOTE, 2=TRACK, 3=BRAKING */
    uint16_t bat_mv;
    uint8_t  bat_pct;
    bool     bat_low;
    int16_t  vl_mms;
    int16_t  vr_mms;
    int16_t  tl_mms;
    int16_t  tr_mms;
    int16_t  track_err;
    bool     mos_active;
    bool     track_lost;

    /* TRK 8 路循迹与环境底噪 */
    uint8_t  track_raw[8];
    uint8_t  track_env[8];          /* 8 路自动校准的环境光均值 */
    uint8_t  track_mask;
    uint8_t  track_th;
    uint8_t  track_pol;             /* 0=黑线值低, 1=黑线值高 */
    uint8_t  track_diff;            /* 1=扣除环境光均值 */

    /* 自动校准状态与白底/黑底采样记录 */
    bool     env_cal_active;
    int64_t  env_cal_start_us;
    bool     cal_white_ok;
    uint8_t  cal_white_val;
    bool     cal_black_ok;
    uint8_t  cal_black_val;

    /* 舵机状态与三点校准 (左90° / 中位0° / 右90°) */
    uint16_t servo_pulse_us;
    int16_t  servo_angle_deg;
    uint16_t servo_left_us;
    uint16_t servo_center_us;
    uint16_t servo_right_us;

    /* PARAM 可调参数 */
    int16_t  track_speed_mms;
    int16_t  remote_max_mms;
    int16_t  remote_turn_mms;
    float    pid_l[3];              /* kp, ki, kd */
    float    pid_r[3];
    float    pid_s[3];
    bool     manual_mos;
    uint16_t tel_period_ms;
    uint8_t  track_laps;            /* 0=不限圈, 1..99=停止线目标圈数 */
    int64_t  track_laps_edit_us;    /* 屏端最近一次本地修改圈数时间，防旧遥测帧回写抖动 */

    /* 链路、Wi-Fi 与 BLE 状态 */
    int64_t  stm32_last_rx_us;
    bool     stm32_online;
    bool     ble_connected;
    uint32_t ble_rx_cnt;
    uint32_t ble_tx_cnt;
    uint8_t  wifi_sta_cnt;
    uint8_t  ws_clients;
    uint32_t ws_rx_cnt;
    char     wifi_ssid[33];
    char     wifi_pass[65];

    /* 轻提示消息 (来自 STM32 OK/ERR/PONG) */
    uint32_t toast_seq;
    char     toast_msg[128];
} car_state_t;

void app_car_state_init(void);
void app_car_state_lock(void);
void app_car_state_unlock(void);
car_state_t *app_car_state_mut_locked(void);
void app_car_state_snapshot(car_state_t *out);
void app_car_state_set_toast(const char *msg);

#endif /* APP_CAR_STATE_H */
