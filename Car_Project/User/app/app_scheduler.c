/**
 * @file    app_scheduler.c
 * @brief   基于 SysTick 1ms 时基的非阻塞时间片调度器实现
 */

#include "app_scheduler.h"

app_task_flags_t g_sched_flags = {0};

static volatile uint32_t s_ms_counter = 0U;
static volatile uint16_t s_tel_period_ms = TELEMETRY_DEFAULT_PERIOD_MS;
static volatile uint16_t s_tel_acc_ms = 0U;
static volatile uint8_t  s_cnt_10ms = 0U;
static volatile uint8_t  s_cnt_100ms = 0U;

void app_scheduler_init(void)
{
    g_sched_flags.track_1ms = 0U;
    g_sched_flags.control_10ms = 0U;
    g_sched_flags.key_10ms = 0U;
    g_sched_flags.battery_100ms = 0U;
    g_sched_flags.led_100ms = 0U;
    g_sched_flags.telemetry = 0U;
    s_ms_counter = 0U;
    s_cnt_10ms = 0U;
    s_cnt_100ms = 0U;
    s_tel_acc_ms = 0U;
}

void app_scheduler_set_telemetry_period(uint16_t period_ms)
{
    s_tel_period_ms = period_ms;
    s_tel_acc_ms = 0U;
}

void app_scheduler_tick_isr(void)
{
    s_ms_counter++;

    /* 1ms 循迹分时步进 */
    g_sched_flags.track_1ms = 1U;

    /* 10ms 速度闭环与按键扫描 */
    if (++s_cnt_10ms >= TASK_CONTROL_PERIOD_MS)
    {
        s_cnt_10ms = 0U;
        g_sched_flags.control_10ms = 1U;
        g_sched_flags.key_10ms = 1U;
    }

    /* 100ms 电池采样与状态灯 */
    if (++s_cnt_100ms >= TASK_BATTERY_PERIOD_MS)
    {
        s_cnt_100ms = 0U;
        g_sched_flags.battery_100ms = 1U;
        g_sched_flags.led_100ms = 1U;
    }

    /* 可配周期遥测上报 */
    uint16_t tel_period = s_tel_period_ms;
    if (tel_period > 0U)
    {
        if (++s_tel_acc_ms >= tel_period)
        {
            s_tel_acc_ms = 0U;
            g_sched_flags.telemetry = 1U;
        }
    }
}

uint32_t app_scheduler_get_ms(void)
{
    return s_ms_counter;
}
