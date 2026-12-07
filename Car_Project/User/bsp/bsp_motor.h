/**
 * @file    bsp_motor.h
 * @brief   CP2119LDTR(XBLW) 双路直流电机慢衰减（电子刹车调速）驱动
 */

#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include "board_config.h"

typedef enum
{
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1,
} bsp_motor_id_t;

void bsp_motor_init(void);
void bsp_motor_set_pwm(bsp_motor_id_t id, int16_t pwm);
void bsp_motor_set_pwm_both(int16_t left_pwm, int16_t right_pwm);
void bsp_motor_brake(bsp_motor_id_t id);
void bsp_motor_brake_all(void);
void bsp_motor_coast(bsp_motor_id_t id);
void bsp_motor_coast_all(void);

#endif /* BSP_MOTOR_H */
