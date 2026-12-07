/**
 * @file    app_scheduler.h
 * @brief   基于 SysTick 1ms 时基的非阻塞时间片调度器
 */

#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H

#include "board_config.h"

typedef struct
{
    volatile uint8_t track_1ms;
    volatile uint8_t control_10ms;
    volatile uint8_t key_10ms;
    volatile uint8_t battery_100ms;
    volatile uint8_t led_100ms;
    volatile uint8_t telemetry;
} app_task_flags_t;

extern app_task_flags_t g_sched_flags;

void     app_scheduler_init(void);
void     app_scheduler_set_telemetry_period(uint16_t period_ms);
void     app_scheduler_tick_isr(void);
uint32_t app_scheduler_get_ms(void);

#endif /* APP_SCHEDULER_H */
