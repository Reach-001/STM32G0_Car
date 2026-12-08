/**
 * @file    app_car.h
 * @brief   整车非阻塞状态机与主调度入口
 */

#ifndef APP_CAR_H
#define APP_CAR_H

#include "board_config.h"

typedef enum
{
    CAR_MODE_IDLE = 0,      /* 待机：电机自由滑行，可手推小车校准 */
    CAR_MODE_REMOTE = 1,    /* 蓝牙/串口遥控模式：双轮独立速度 PID */
    CAR_MODE_TRACK = 2,     /* 自动循迹模式：自动开红外 + 转向 PD + 双轮速度 PID */
    CAR_MODE_BRAKING = 3,   /* 短暂电子刹车过渡态 (300ms 后自动释放为 IDLE 滑行) */
} app_car_mode_t;

void           app_car_init(void);
void           app_car_poll(void);

void           app_car_set_mode(app_car_mode_t mode);
app_car_mode_t app_car_get_mode(void);
void           app_car_remote_csv(int16_t speed_pct, int16_t angle_deg);
void           app_car_remote_legacy(char dir_cmd);
bool           app_car_is_estop_locked(void);
bool           app_car_is_track_lost(void);
uint8_t        app_car_get_stop_reason(void);
uint8_t        app_car_get_lap_count(void);
uint32_t       app_car_get_track_elapsed_ms(void);
uint32_t       app_car_get_last_lap_ms(void);
void           app_car_emergency_stop(void);
bool           app_car_arm(void);
bool           app_car_is_stationary(void);
void           app_car_stop_with_brake(void);
void           app_car_set_manual_mos(bool on);
bool           app_car_get_manual_mos(void);
void           app_car_apply_params(void);
bool           app_car_save_params_safe(void);

#endif /* APP_CAR_H */
