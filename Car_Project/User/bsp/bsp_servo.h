/**
 * @file    bsp_servo.h
 * @brief   PB1 (TIM14_CH1) 50Hz 舵机驱动与三点限位校准（左限位 / 中位 / 右限位）
 */

#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include "board_config.h"

void     bsp_servo_init(void);
void     bsp_servo_set_cal(uint16_t left_us, uint16_t center_us, uint16_t right_us);
void     bsp_servo_set_pulse_us(uint16_t pulse_us);
void     bsp_servo_set_ratio(int16_t pct);      /* -100=左限位, 0=中位, +100=右限位 */
void     bsp_servo_disable(void);

uint16_t bsp_servo_get_pulse_us(void);
int16_t  bsp_servo_get_ratio_pct(void);
bool     bsp_servo_is_enabled(void);

#endif /* BSP_SERVO_H */
