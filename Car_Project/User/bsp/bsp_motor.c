/**
 * @file    bsp_motor.c
 * @brief   CP2119LDTR(XBLW) 双路直流电机慢衰减（电子刹车调速）实现
 *
 * CP2119 真值表:
 *   FI=0, BI=0 -> 自由滑行/待机 (Coast)
 *   FI=1, BI=0 -> 正转 (Forward)
 *   FI=0, BI=1 -> 反转 (Reverse)
 *   FI=1, BI=1 -> 电子刹车 (Brake)
 *
 * 慢衰减调速 (TIM1 PWM1, ARR=3199, 满电平 CCR=3200):
 *   正转占空比 d: FI = 3200, BI = 3200 - d  (低电平驱动, 高电平刹车续流)
 *   反转占空比 d: FI = 3200 - d, BI = 3200
 */

#include "bsp_motor.h"
#include "tim.h"

static void motor_write_channels(bsp_motor_id_t id, uint32_t fi_ccr, uint32_t bi_ccr)
{
    if (id == MOTOR_LEFT)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, fi_ccr);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, bi_ccr);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, fi_ccr);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, bi_ccr);
    }
}

void bsp_motor_init(void)
{
    bsp_motor_coast_all();
    htim1.Instance->EGR = TIM_EGR_UG;

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }
}

void bsp_motor_set_pwm(bsp_motor_id_t id, int16_t pwm)
{
    int32_t signed_pwm = (id == MOTOR_LEFT)
                             ? ((int32_t)pwm * MOTOR_LEFT_DIR_SIGN)
                             : ((int32_t)pwm * MOTOR_RIGHT_DIR_SIGN);

    if (signed_pwm == 0)
    {
        bsp_motor_brake(id);
        return;
    }

    uint32_t duty = (uint32_t)((signed_pwm > 0) ? signed_pwm : -signed_pwm);
    if (MOTOR_DEADZONE > 0)
    {
        duty += (uint32_t)MOTOR_DEADZONE;
    }
    if (duty > MOTOR_PWM_PERIOD)
    {
        duty = MOTOR_PWM_PERIOD;
    }

    uint32_t comp = MOTOR_PWM_PERIOD - duty;
    if (signed_pwm > 0)
    {
        motor_write_channels(id, MOTOR_PWM_PERIOD, comp);
    }
    else
    {
        motor_write_channels(id, comp, MOTOR_PWM_PERIOD);
    }
}

void bsp_motor_set_pwm_both(int16_t left_pwm, int16_t right_pwm)
{
    bsp_motor_set_pwm(MOTOR_LEFT, left_pwm);
    bsp_motor_set_pwm(MOTOR_RIGHT, right_pwm);
}

void bsp_motor_brake(bsp_motor_id_t id)
{
    motor_write_channels(id, MOTOR_PWM_PERIOD, MOTOR_PWM_PERIOD);
}

void bsp_motor_brake_all(void)
{
    bsp_motor_brake(MOTOR_LEFT);
    bsp_motor_brake(MOTOR_RIGHT);
}

void bsp_motor_coast(bsp_motor_id_t id)
{
    motor_write_channels(id, 0U, 0U);
}

void bsp_motor_coast_all(void)
{
    bsp_motor_coast(MOTOR_LEFT);
    bsp_motor_coast(MOTOR_RIGHT);
}
