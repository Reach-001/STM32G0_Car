/**
 * @file    app_param.h
 * @brief   全局运行参数表（支持串口在线调参与内部 Flash 掉电保存）
 */

#ifndef APP_PARAM_H
#define APP_PARAM_H

#include "board_config.h"

typedef struct
{
    float    vel_l_kp;
    float    vel_l_ki;
    float    vel_l_kd;

    float    vel_r_kp;
    float    vel_r_ki;
    float    vel_r_kd;

    float    steer_kp;
    float    steer_ki;
    float    steer_kd;

    int16_t  track_speed_mms;
    int16_t  remote_max_speed_mms;
    int16_t  remote_turn_speed_mms;

    uint16_t telemetry_period_ms;   /* 0=关闭, 否则 20..2000 ms */
    uint8_t  track_threshold;       /* 0..255 */
    uint8_t  track_black_is_high;   /* 0=黑线值低, 1=黑线值高 */
    uint8_t  track_diff_mode;       /* 保留字段: 1=扣除 env_base 环境光均值 */
    uint8_t  track_laps;            /* 巡线目标圈数: 0=不限圈(忽略停止线), 1..99=跑满停机，默认 1 */
    uint8_t  track_env_base[TRACK_SENSOR_NUM]; /* 8 路自动校准的环境光均值 */

    uint16_t servo_left_us;         /* 舵机左 90° (-90°) 脉宽 (500..2500 us) */
    uint16_t servo_center_us;       /* 舵机中位 0° 脉宽 (500..2500 us) */
    uint16_t servo_right_us;        /* 舵机右 90° (+90°) 脉宽 (500..2500 us) */
    uint16_t servo_reserved;
} app_param_t;

void        app_param_init(void);
void        app_param_load_defaults(void);
void        app_param_sanitize(app_param_t *p);
app_param_t *app_param_get_mut(void);
const app_param_t *app_param_get(void);
bool        app_param_save_to_flash(void);
bool        app_param_is_loaded_from_flash(void);

#endif /* APP_PARAM_H */
