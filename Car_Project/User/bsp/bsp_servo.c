/**
 * @file    bsp_servo.c
 * @brief   PB1 (TIM14_CH1, 1us/tick, 20ms 周期) 舵机驱动与三点分段线性校准实现
 */

#include "bsp_servo.h"
#include "tim.h"

static uint16_t s_left_us   = SERVO_DEFAULT_LEFT_US;
static uint16_t s_center_us = SERVO_DEFAULT_CENTER_US;
static uint16_t s_right_us  = SERVO_DEFAULT_RIGHT_US;
static uint16_t s_pulse_us  = SERVO_DEFAULT_CENTER_US;
static bool     s_enabled   = false;

static uint16_t clamp_pulse(int32_t us)
{
    if (us < (int32_t)SERVO_PULSE_MIN_US) return SERVO_PULSE_MIN_US;
    if (us > (int32_t)SERVO_PULSE_MAX_US) return SERVO_PULSE_MAX_US;
    return (uint16_t)us;
}

void bsp_servo_init(void)
{
    s_left_us   = SERVO_DEFAULT_LEFT_US;
    s_center_us = SERVO_DEFAULT_CENTER_US;
    s_right_us  = SERVO_DEFAULT_RIGHT_US;
    s_pulse_us  = s_center_us;
    s_enabled   = false;
    bsp_servo_set_pulse_us(s_center_us);
}

void bsp_servo_set_cal(uint16_t left_us, uint16_t center_us, uint16_t right_us)
{
    s_left_us   = clamp_pulse((int32_t)left_us);
    s_center_us = clamp_pulse((int32_t)center_us);
    s_right_us  = clamp_pulse((int32_t)right_us);
}

void bsp_servo_set_pulse_us(uint16_t pulse_us)
{
    uint16_t clamped = clamp_pulse((int32_t)pulse_us);
    s_pulse_us = clamped;
    __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, clamped);
    if (!s_enabled)
    {
        (void)HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
        s_enabled = true;
    }
}

void bsp_servo_set_ratio(int16_t pct)
{
    if (pct < -100) pct = -100;
    if (pct > 100)  pct = 100;

    int32_t us = (int32_t)s_center_us;
    if (pct < 0)
    {
        int32_t diff = (int32_t)s_left_us - (int32_t)s_center_us;
        us = (int32_t)s_center_us + (diff * (int32_t)(-pct)) / 100;
    }
    else if (pct > 0)
    {
        int32_t diff = (int32_t)s_right_us - (int32_t)s_center_us;
        us = (int32_t)s_center_us + (diff * (int32_t)pct) / 100;
    }

    /* 限幅在左/中/右三点包络区间内，既防机械顶死，又避免误标定导致回中位偏离 */
    int32_t lo = (int32_t)s_center_us;
    int32_t hi = (int32_t)s_center_us;
    if ((int32_t)s_left_us  < lo) lo = (int32_t)s_left_us;
    if ((int32_t)s_right_us < lo) lo = (int32_t)s_right_us;
    if ((int32_t)s_left_us  > hi) hi = (int32_t)s_left_us;
    if ((int32_t)s_right_us > hi) hi = (int32_t)s_right_us;
    if (us < lo) us = lo;
    if (us > hi) us = hi;

    bsp_servo_set_pulse_us(clamp_pulse(us));
}

void bsp_servo_disable(void)
{
    if (s_enabled)
    {
        (void)HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);
        s_enabled = false;
    }
}

uint16_t bsp_servo_get_pulse_us(void)
{
    return s_pulse_us;
}

int16_t bsp_servo_get_ratio_pct(void)
{
    int32_t d_cur   = (int32_t)s_pulse_us - (int32_t)s_center_us;
    int32_t d_left  = (int32_t)s_left_us  - (int32_t)s_center_us;
    int32_t d_right = (int32_t)s_right_us - (int32_t)s_center_us;

    if (d_cur == 0)
    {
        return 0;
    }

    int32_t pct = 0;
    /* 若左右限位误标在中位同侧，按更接近目标限位的一侧估算，避免方向反转 */
    bool same_side = ((d_left > 0 && d_right > 0) || (d_left < 0 && d_right < 0));
    if (same_side)
    {
        int32_t dist_l = (s_pulse_us > s_left_us)  ? (int32_t)(s_pulse_us - s_left_us)  : (int32_t)(s_left_us - s_pulse_us);
        int32_t dist_r = (s_pulse_us > s_right_us) ? (int32_t)(s_pulse_us - s_right_us) : (int32_t)(s_right_us - s_pulse_us);
        if (dist_l <= dist_r)
        {
            pct = -(d_cur * 100) / d_left;
        }
        else
        {
            pct = (d_cur * 100) / d_right;
        }
    }
    else if ((d_cur > 0 && d_left > 0) || (d_cur < 0 && d_left < 0))
    {
        pct = -(d_cur * 100) / d_left;
    }
    else if ((d_cur > 0 && d_right > 0) || (d_cur < 0 && d_right < 0))
    {
        pct = (d_cur * 100) / d_right;
    }

    if (pct < -150) pct = -150;
    if (pct > 150)  pct = 150;
    return (int16_t)pct;
}

bool bsp_servo_is_enabled(void)
{
    return s_enabled;
}
