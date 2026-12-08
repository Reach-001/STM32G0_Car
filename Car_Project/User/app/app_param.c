/**
 * @file    app_param.c
 * @brief   全局运行参数表与 Flash 存取实现
 */

#include "app_param.h"
#include "bsp_flash_param.h"
#include <math.h>
#include <string.h>

static app_param_t s_param;
static bool        s_loaded_from_flash = false;

static float clamp_f(float v, float lo, float hi)
{
    if (!isfinite(v))
    {
        return lo;
    }
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int16_t clamp_i16(int16_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void app_param_load_defaults(void)
{
    memset(&s_param, 0, sizeof(s_param));
    s_param.vel_l_kp = DEFAULT_PID_VEL_KP;
    s_param.vel_l_ki = DEFAULT_PID_VEL_KI;
    s_param.vel_l_kd = DEFAULT_PID_VEL_KD;

    s_param.vel_r_kp = DEFAULT_PID_VEL_KP;
    s_param.vel_r_ki = DEFAULT_PID_VEL_KI;
    s_param.vel_r_kd = DEFAULT_PID_VEL_KD;

    s_param.steer_kp = DEFAULT_PID_STEER_KP;
    s_param.steer_ki = DEFAULT_PID_STEER_KI;
    s_param.steer_kd = DEFAULT_PID_STEER_KD;

    s_param.track_speed_mms = DEFAULT_TRACK_SPEED_MMS;
    s_param.remote_max_speed_mms = DEFAULT_REMOTE_MAX_SPEED_MMS;
    s_param.remote_turn_speed_mms = DEFAULT_REMOTE_TURN_SPEED_MMS;

    s_param.telemetry_period_ms = TELEMETRY_DEFAULT_PERIOD_MS;
    s_param.track_threshold = TRACK_DEFAULT_THRESHOLD;
    s_param.track_black_is_high = TRACK_DEFAULT_BLACK_IS_HIGH;
    s_param.track_diff_mode = TRACK_DEFAULT_DIFF_MODE;
    s_param.track_laps = TRACK_DEFAULT_LAPS;

    s_param.servo_left_us = SERVO_DEFAULT_LEFT_US;
    s_param.servo_center_us = SERVO_DEFAULT_CENTER_US;
    s_param.servo_right_us = SERVO_DEFAULT_RIGHT_US;
    s_param.servo_reserved = 3U; /* bit0=1: 阿克曼转向外环量纲; bit1=1: 巡线目标圈数已初始化 */
}

void app_param_sanitize(app_param_t *p)
{
    if (p == NULL)
    {
        return;
    }
    p->vel_l_kp = clamp_f(p->vel_l_kp, 0.0f, 50.0f);
    p->vel_l_ki = clamp_f(p->vel_l_ki, 0.0f, 20.0f);
    p->vel_l_kd = clamp_f(p->vel_l_kd, 0.0f, 20.0f);

    p->vel_r_kp = clamp_f(p->vel_r_kp, 0.0f, 50.0f);
    p->vel_r_ki = clamp_f(p->vel_r_ki, 0.0f, 20.0f);
    p->vel_r_kd = clamp_f(p->vel_r_kd, 0.0f, 20.0f);

    p->steer_kp = clamp_f(p->steer_kp, 0.0f, 50.0f);
    p->steer_ki = clamp_f(p->steer_ki, 0.0f, 10.0f);
    p->steer_kd = clamp_f(p->steer_kd, 0.0f, 30.0f);

    p->track_speed_mms = clamp_i16(p->track_speed_mms, 0, SPEED_LIMIT_MAX_MMS);
    p->remote_max_speed_mms = clamp_i16(p->remote_max_speed_mms, 100, SPEED_LIMIT_MAX_MMS);
    p->remote_turn_speed_mms = clamp_i16(p->remote_turn_speed_mms, 100, SPEED_LIMIT_MAX_MMS);

    if (p->telemetry_period_ms != 0U)
    {
        if (p->telemetry_period_ms < TELEMETRY_MIN_PERIOD_MS)
        {
            p->telemetry_period_ms = TELEMETRY_MIN_PERIOD_MS;
        }
        else if (p->telemetry_period_ms > TELEMETRY_MAX_PERIOD_MS)
        {
            p->telemetry_period_ms = TELEMETRY_MAX_PERIOD_MS;
        }
    }

    p->track_black_is_high = (p->track_black_is_high != 0U) ? 1U : 0U;
    p->track_diff_mode = (p->track_diff_mode != 0U) ? 1U : 0U;
    if (p->track_laps > TRACK_LAPS_MAX) p->track_laps = TRACK_LAPS_MAX;

    if (p->servo_left_us < SERVO_PULSE_MIN_US)     p->servo_left_us = SERVO_PULSE_MIN_US;
    if (p->servo_left_us > SERVO_PULSE_MAX_US)     p->servo_left_us = SERVO_PULSE_MAX_US;
    if (p->servo_center_us < SERVO_PULSE_MIN_US)   p->servo_center_us = SERVO_PULSE_MIN_US;
    if (p->servo_center_us > SERVO_PULSE_MAX_US)   p->servo_center_us = SERVO_PULSE_MAX_US;
    if (p->servo_right_us < SERVO_PULSE_MIN_US)    p->servo_right_us = SERVO_PULSE_MIN_US;
    if (p->servo_right_us > SERVO_PULSE_MAX_US)    p->servo_right_us = SERVO_PULSE_MAX_US;
}

void app_param_init(void)
{
    app_param_t loaded;
    if (bsp_flash_param_read(&loaded, sizeof(loaded)))
    {
        /* 平滑迁移旧版差速转向 PID 到阿克曼量纲，保留用户已保存的红外与舵机校准值 */
        if ((loaded.servo_reserved & 1U) == 0U)
        {
            loaded.steer_kp = DEFAULT_PID_STEER_KP;
            loaded.steer_ki = DEFAULT_PID_STEER_KI;
            loaded.steer_kd = DEFAULT_PID_STEER_KD;
            loaded.servo_reserved |= 1U;
        }
        /* 平滑迁移旧版 Flash 参数：将原 reserved=0 迁移为默认 1 圈 */
        if ((loaded.servo_reserved & 2U) == 0U)
        {
            loaded.track_laps = TRACK_DEFAULT_LAPS;
            loaded.servo_reserved |= 2U;
        }
        app_param_sanitize(&loaded);
        s_param = loaded;
        s_loaded_from_flash = true;
    }
    else
    {
        app_param_load_defaults();
        s_loaded_from_flash = false;
    }
}

app_param_t *app_param_get_mut(void)
{
    return &s_param;
}

const app_param_t *app_param_get(void)
{
    return &s_param;
}

bool app_param_save_to_flash(void)
{
    app_param_sanitize(&s_param);
    return bsp_flash_param_write(&s_param, sizeof(s_param));
}

bool app_param_is_loaded_from_flash(void)
{
    return s_loaded_from_flash;
}
