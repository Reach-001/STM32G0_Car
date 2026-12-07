/**
 * @file    app_control.h
 * @brief   阿克曼前轮舵机转向 + 后双轮独立速度闭环 PID + 电子差速控制
 */

#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include "board_config.h"

typedef struct
{
    float   meas_vl_mms;    /* 左后轮实测线速度 (mm/s) */
    float   meas_vr_mms;    /* 右后轮实测线速度 (mm/s) */
    int16_t target_vl_mms;  /* 左后轮目标线速度 (mm/s) */
    int16_t target_vr_mms;  /* 右后轮目标线速度 (mm/s) */
    int16_t steer_pct;      /* 当前阿克曼前轮打角比例 [-100, +100] (负左正右) */
    int16_t pwm_l;          /* 左后轮计算输出 PWM */
    int16_t pwm_r;          /* 右后轮计算输出 PWM */
} app_control_state_t;

void                       app_control_init(void);
void                       app_control_reset(void);
void                       app_control_set_target_wheel_mms(int16_t left_mms, int16_t right_mms);
void                       app_control_apply_ackermann(float v_center_mms, float steer_pct);
void                       app_control_set_remote_csv(int16_t speed_pct, int16_t angle_deg);
void                       app_control_compute_track_targets(int16_t track_error);
void                       app_control_update_10ms(bool output_active);
const app_control_state_t *app_control_get_state(void);

#endif /* APP_CONTROL_H */
