/**
 * @file    app_car.c
 * @brief   整车状态机、任务调度与安全保护实现
 */

#include "app_car.h"
#include "app_control.h"
#include "app_param.h"
#include "app_protocol.h"
#include "app_scheduler.h"
#include "bsp_battery.h"
#include "bsp_encoder.h"
#include "bsp_io.h"
#include "bsp_mos.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "bsp_track.h"
#include "bsp_uart_link.h"

static app_car_mode_t s_mode = CAR_MODE_IDLE;
static bool           s_manual_mos = false;
static uint32_t       s_brake_start_ms = 0U;
static uint32_t       s_remote_zero_start_ms = 0U;
static bool           s_remote_is_zero = true;
static uint16_t       s_track_lost_cnt = 0U;
static int16_t        s_track_last_error = 0;

static void car_sync_ir_state(void)
{
    /* 巡线模式下强制开启红外；其他模式按手动 MOS 校准开关控制 */
    bool need_ir = (s_mode == CAR_MODE_TRACK) || s_manual_mos;
    bsp_track_set_ir_active(need_ir);
}

void app_car_apply_params(void)
{
    const app_param_t *p = app_param_get();
    bsp_track_set_env_base(p->track_env_base);
    bsp_track_set_config(p->track_threshold,
                         p->track_black_is_high != 0U,
                         p->track_diff_mode != 0U);
    bsp_servo_set_cal(p->servo_left_us, p->servo_center_us, p->servo_right_us);
    app_scheduler_set_telemetry_period(p->telemetry_period_ms);
}

void app_car_init(void)
{
    app_param_init();
    bsp_io_init();
    bsp_mos_init();
    bsp_motor_init();
    bsp_servo_init();
    bsp_encoder_init();
    bsp_battery_init();
    bsp_track_init();
    bsp_uart_link_init();

    app_control_init();
    app_scheduler_init();
    app_protocol_init();

    s_mode = CAR_MODE_IDLE;
    s_manual_mos = false;
    s_remote_is_zero = true;
    s_track_lost_cnt = 0U;
    s_track_last_error = 0;

    app_car_apply_params();
    bsp_servo_set_ratio(0);
    car_sync_ir_state();
    bsp_motor_coast_all();
}

void app_car_stop_with_brake(void)
{
    app_control_reset();
    if (s_mode == CAR_MODE_IDLE)
    {
        bsp_motor_coast_all();
        return;
    }

    /* 退出运行态时同步回正前轮舵机 */
    bsp_servo_set_ratio(0);
    s_mode = CAR_MODE_BRAKING;
    s_brake_start_ms = app_scheduler_get_ms();
    bsp_motor_brake_all();
    car_sync_ir_state();
}

void app_car_set_mode(app_car_mode_t mode)
{
    if (mode == CAR_MODE_IDLE)
    {
        if (s_mode == CAR_MODE_REMOTE || s_mode == CAR_MODE_TRACK)
        {
            app_car_stop_with_brake();
        }
        else
        {
            s_mode = CAR_MODE_IDLE;
            app_control_reset();
            bsp_motor_coast_all();
            car_sync_ir_state();
        }
        return;
    }

    if (mode == CAR_MODE_REMOTE)
    {
        if (s_mode != CAR_MODE_REMOTE)
        {
            app_control_reset();
            s_remote_is_zero = true;
            s_remote_zero_start_ms = app_scheduler_get_ms();
        }
        s_mode = CAR_MODE_REMOTE;
        car_sync_ir_state();
        return;
    }

    if (mode == CAR_MODE_TRACK)
    {
        app_control_reset();
        s_track_lost_cnt = 0U;
        s_track_last_error = 0;
        s_mode = CAR_MODE_TRACK;
        car_sync_ir_state();
        return;
    }
}

app_car_mode_t app_car_get_mode(void)
{
    return s_mode;
}

void app_car_remote_csv(int16_t speed_pct, int16_t angle_deg)
{
    if (speed_pct == 0 && angle_deg == 0)
    {
        app_control_set_target_wheel_mms(0, 0);
        if (s_mode == CAR_MODE_REMOTE || s_mode == CAR_MODE_TRACK)
        {
            s_remote_is_zero = true;
            s_remote_zero_start_ms = app_scheduler_get_ms();
            app_car_stop_with_brake();
        }
        return;
    }

    if (s_mode != CAR_MODE_REMOTE)
    {
        app_control_reset();
        s_mode = CAR_MODE_REMOTE;
        car_sync_ir_state();
    }

    /* 若仅打方向但速度为 0，只转前轮舵机、后轮保持静止防拖胎 */
    s_remote_is_zero = (speed_pct == 0);
    if (s_remote_is_zero)
    {
        s_remote_zero_start_ms = app_scheduler_get_ms();
    }
    app_control_set_remote_csv(speed_pct, angle_deg);
}

void app_car_remote_legacy(char dir_cmd)
{
    switch (dir_cmd)
    {
        case 'F': app_car_remote_csv(70, 0);    break;
        case 'B': app_car_remote_csv(-70, 0);   break;
        case 'L': app_car_remote_csv(40, -45);  break;
        case 'R': app_car_remote_csv(40, 45);   break;
        case 'S':
        default:
            app_car_remote_csv(0, 0);
            break;
    }
}

void app_car_set_manual_mos(bool on)
{
    s_manual_mos = on;
    car_sync_ir_state();
}

bool app_car_get_manual_mos(void)
{
    return s_manual_mos;
}

bool app_car_save_params_safe(void)
{
    /* Flash 擦写期间 CPU 会短暂暂停，写前强制停机释放电机确保安全 */
    app_control_reset();
    s_mode = CAR_MODE_IDLE;
    bsp_motor_coast_all();
    car_sync_ir_state();
    return app_param_save_to_flash();
}

static void car_handle_keys(void)
{
    /* KEY1: 短按启停自动巡线 */
    if (bsp_key_pop_event(BSP_KEY_1) == BSP_KEY_EVT_SHORT_PRESS)
    {
        if (s_mode == CAR_MODE_TRACK)
        {
            app_car_stop_with_brake();
        }
        else
        {
            app_car_set_mode(CAR_MODE_TRACK);
        }
    }

    /* KEY2: 短按切换红外 MOS 校准开关 */
    if (bsp_key_pop_event(BSP_KEY_2) == BSP_KEY_EVT_SHORT_PRESS)
    {
        app_car_set_manual_mos(!s_manual_mos);
    }

    /* KEY3: 急停（电子刹车后滑行） */
    if (bsp_key_pop_event(BSP_KEY_3) != BSP_KEY_EVT_NONE)
    {
        app_car_stop_with_brake();
    }
}

static void car_task_control_10ms(void)
{
    uint32_t now = app_scheduler_get_ms();

    switch (s_mode)
    {
        case CAR_MODE_IDLE:
            app_control_update_10ms(false);
            bsp_motor_coast_all();
            break;

        case CAR_MODE_BRAKING:
            app_control_update_10ms(false);
            bsp_motor_brake_all();
            if ((uint32_t)(now - s_brake_start_ms) >= MOTOR_BRAKE_STOP_MS)
            {
                s_mode = CAR_MODE_IDLE;
                bsp_motor_coast_all();
                car_sync_ir_state();
            }
            break;

        case CAR_MODE_REMOTE:
            if (s_remote_is_zero &&
                (uint32_t)(now - s_remote_zero_start_ms) >= MOTOR_REMOTE_IDLE_COAST_MS)
            {
                /* 无人操作静止超时，自动回到 IDLE 释放为自由滑行 */
                s_mode = CAR_MODE_IDLE;
                app_control_reset();
                app_control_update_10ms(false);
                bsp_motor_coast_all();
                car_sync_ir_state();
            }
            else
            {
                app_control_update_10ms(true);
            }
            break;

        case CAR_MODE_TRACK:
        {
            const bsp_track_data_t *trk = bsp_track_get_data();
            if (!trk->ready)
            {
                /* 循迹板掉线，立即刹停保护 */
                app_car_stop_with_brake();
                app_control_update_10ms(false);
                break;
            }

            if (trk->lost)
            {
                s_track_lost_cnt++;
                if (s_track_lost_cnt >= TRACK_LOST_MAX_COUNT)
                {
                    app_car_stop_with_brake();
                    app_control_update_10ms(false);
                    break;
                }
                /* 短时丢线沿用上次偏差方向寻回 */
                app_control_compute_track_targets(s_track_last_error);
            }
            else
            {
                s_track_lost_cnt = 0U;
                s_track_last_error = trk->error;
                app_control_compute_track_targets(trk->error);
            }

            app_control_update_10ms(true);
            break;
        }
    }
}

static void car_task_led_100ms(void)
{
    static uint8_t tick = 0U;
    tick++;

    /* LED1 指示整车模式: IDLE 慢闪(1Hz), REMOTE 双闪, TRACK 快闪(5Hz), BRAKING 常亮 */
    switch (s_mode)
    {
        case CAR_MODE_IDLE:
            bsp_led_set(1U, (tick % 10U) < 2U);
            break;
        case CAR_MODE_REMOTE:
            bsp_led_set(1U, ((tick % 10U) == 0U) || ((tick % 10U) == 2U));
            break;
        case CAR_MODE_TRACK:
            bsp_led_set(1U, (tick % 2U) == 0U);
            break;
        case CAR_MODE_BRAKING:
            bsp_led_set(1U, true);
            break;
    }

    /* LED2 指示低压告警（低电快闪，否则指示红外 MOS 状态） */
    const bsp_battery_info_t *bat = bsp_battery_get_info();
    if (bat->low_alarm)
    {
        bsp_led_set(2U, (tick % 2U) == 0U);
    }
    else
    {
        bsp_led_set(2U, bsp_track_is_ir_active());
    }
}

void app_car_poll(void)
{
    /* 1. 串口协议解析每循环执行，保证遥控零延迟 */
    app_protocol_poll();

    /* 2. 1ms 循迹传感器非阻塞步进采样与自动校准完成回调 */
    if (g_sched_flags.track_1ms)
    {
        g_sched_flags.track_1ms = 0U;
        bsp_track_step_1ms();

        bsp_track_cal_event_t evt;
        if (bsp_track_pop_cal_event(&evt))
        {
            if (evt.env_just_done)
            {
                const bsp_track_data_t *trk = bsp_track_get_data();
                app_param_t *p = app_param_get_mut();
                for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
                {
                    p->track_env_base[i] = trk->env_base[i];
                }
                s_manual_mos = true;
                app_protocol_notify_env_cal_done();
            }
            if (evt.white_just_done)
            {
                s_manual_mos = true;
                app_protocol_notify_surface_cal_done(true, evt.white_val);
            }
            if (evt.black_just_done)
            {
                s_manual_mos = true;
                app_protocol_notify_surface_cal_done(false, evt.black_val);
            }
            if (evt.th_just_done)
            {
                if (evt.th_ok)
                {
                    app_param_get_mut()->track_threshold = evt.th_result;
                }
                app_protocol_notify_th_cal_done(evt.th_ok, evt.th_result, evt.th_min, evt.th_max);
            }
        }
    }

    /* 3. 10ms 速度闭环与状态机控制 */
    if (g_sched_flags.control_10ms)
    {
        g_sched_flags.control_10ms = 0U;
        car_task_control_10ms();
    }

    /* 4. 10ms 按键消抖处理 */
    if (g_sched_flags.key_10ms)
    {
        g_sched_flags.key_10ms = 0U;
        bsp_key_scan_10ms();
        car_handle_keys();
    }

    /* 5. 100ms 电池电压采样滤波 */
    if (g_sched_flags.battery_100ms)
    {
        g_sched_flags.battery_100ms = 0U;
        bsp_battery_poll();
    }

    /* 6. 100ms 状态指示灯 */
    if (g_sched_flags.led_100ms)
    {
        g_sched_flags.led_100ms = 0U;
        car_task_led_100ms();
    }

    /* 7. 可配周期遥测数据上报 */
    if (g_sched_flags.telemetry)
    {
        g_sched_flags.telemetry = 0U;
        app_protocol_send_telemetry();
    }
}
