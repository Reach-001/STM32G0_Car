/**
 * @file    bsp_track.h
 * @brief   8 路 ADS7830 循迹驱动（支持全自动逐路环境光均值扣除 + 白底/黑底定点定阈值）
 */

#ifndef BSP_TRACK_H
#define BSP_TRACK_H

#include "board_config.h"

typedef enum
{
    TRACK_CAL_IDLE = 0,
    TRACK_CAL_ENV_RUNNING,
    TRACK_CAL_WHITE_RUNNING,
    TRACK_CAL_BLACK_RUNNING,
} bsp_track_cal_state_t;

typedef struct
{
    uint8_t  env_base[TRACK_SENSOR_NUM]; /* 每路校准得到的环境光均值 */
    uint8_t  lit[TRACK_SENSOR_NUM];      /* 开灯原始读数 */
    uint8_t  raw[TRACK_SENSOR_NUM];      /* 有效净反射值: max(0, lit - env_base) */
    uint8_t  digital[TRACK_SENSOR_NUM];  /* 二值化结果: 1=检测到黑线, 0=白面 */
    uint8_t  mask;                       /* 8 路二值化位掩码 (bit0=CH0 .. bit7=CH7) */
    int16_t  error;                      /* 加权循迹偏差 [-100, +100] */
    bool     lost;                       /* true=全白丢线 */
    bool     cross;                      /* true=大面积黑线 */
    bool     ready;                      /* true=ADS7830 通信正常 */
} bsp_track_data_t;

typedef struct
{
    bool    env_just_done;
    bool    env_failed;
    bool    white_just_done;
    bool    white_failed;
    bool    black_just_done;
    bool    black_failed;
    uint8_t white_val;
    uint8_t black_val;
    bool    th_just_done;
    bool    th_ok;
    uint8_t th_result;
    uint8_t th_min;
    uint8_t th_max;
} bsp_track_cal_event_t;

void                    bsp_track_init(void);
void                    bsp_track_set_config(uint8_t threshold, bool black_is_high, bool sub_env);
void                    bsp_track_set_env_base(const uint8_t env[TRACK_SENSOR_NUM]);
void                    bsp_track_clear_env_base(void);
void                    bsp_track_set_ir_active(bool active);
bool                    bsp_track_is_ir_active(void);

/* 非阻塞自动校准控制 */
bool                    bsp_track_start_env_cal(void);
bool                    bsp_track_start_white_cal(void);
bool                    bsp_track_start_black_cal(void);
bsp_track_cal_state_t   bsp_track_get_cal_state(void);
bool                    bsp_track_pop_cal_event(bsp_track_cal_event_t *out);

void                    bsp_track_step_1ms(void);
const bsp_track_data_t *bsp_track_get_data(void);

#endif /* BSP_TRACK_H */
