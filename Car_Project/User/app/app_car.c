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
static bool           s_estop_locked = false;
static uint8_t        s_stop_reason = 0U;
static uint32_t       s_brake_start_ms = 0U;
static uint32_t       s_remote_zero_start_ms = 0U;
static uint32_t       s_remote_last_rx_ms = 0U;
static bool           s_remote_is_zero = true;
static uint16_t       s_track_lost_cnt = 0U;
static int16_t        s_track_last_error = 0;
static uint8_t        s_track_last_mask = 0U;
static bool           s_track_outer_lost = false;
static uint8_t        s_track_lap_count = 0U;
static bool           s_stopline_armed = false;
static uint16_t       s_stopline_cooldown_ms = 0U;
static uint16_t       s_stopline_clear_ms = 0U;
static uint16_t       s_stopline_hit_ms = 0U;
static uint32_t       s_track_start_ms = 0U;
static uint32_t       s_track_lap_start_ms = 0U;
static uint32_t       s_track_elapsed_ms = 0U;
static uint32_t       s_track_last_lap_ms = 0U;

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
    s_estop_locked = false;
    s_stop_reason = 0U;
    s_manual_mos = false;
    s_remote_is_zero = true;
    s_remote_last_rx_ms = 0U;
    s_track_lost_cnt = 0U;
    s_track_last_error = 0;
    s_track_last_mask = 0U;
    s_track_outer_lost = false;
    s_track_lap_count = 0U;
    s_stopline_armed = false;
    s_stopline_cooldown_ms = 0U;
    s_stopline_clear_ms = 0U;
    s_stopline_hit_ms = 0U;
    s_track_start_ms = 0U;
    s_track_lap_start_ms = 0U;
    s_track_elapsed_ms = 0U;
    s_track_last_lap_ms = 0U;

    app_car_apply_params();
    bsp_servo_set_ratio(0);
    car_sync_ir_state();
    bsp_motor_coast_all();
}

void app_car_stop_with_brake(void)
{
    if (s_mode == CAR_MODE_TRACK)
    {
        s_track_elapsed_ms = (uint32_t)(app_scheduler_get_ms() - s_track_start_ms);
    }
    s_stop_reason = 1U;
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

uint8_t app_car_get_stop_reason(void)
{
    return s_stop_reason;
}

uint8_t app_car_get_lap_count(void)
{
    return s_track_lap_count;
}

uint32_t app_car_get_track_elapsed_ms(void)
{
    if (s_mode == CAR_MODE_TRACK)
    {
        return (uint32_t)(app_scheduler_get_ms() - s_track_start_ms);
    }
    return s_track_elapsed_ms;
}

uint32_t app_car_get_last_lap_ms(void)
{
    return s_track_last_lap_ms;
}

bool app_car_is_estop_locked(void)
{
    return s_estop_locked;
}

bool app_car_is_track_lost(void)
{
    if (s_mode == CAR_MODE_TRACK)
    {
        return s_track_outer_lost;
    }
    return bsp_track_get_data()->lost;
}

bool app_car_is_stationary(void)
{
    const app_control_state_t *ctrl = app_control_get_state();
    return s_mode == CAR_MODE_IDLE &&
           ctrl->meas_vl_mms > -25.0f && ctrl->meas_vl_mms < 25.0f &&
           ctrl->meas_vr_mms > -25.0f && ctrl->meas_vr_mms < 25.0f &&
           bsp_track_get_cal_state() == TRACK_CAL_IDLE;
}

void app_car_emergency_stop(void)
{
    s_estop_locked = true;
    app_car_stop_with_brake();
    s_mode = CAR_MODE_BRAKING;
    s_brake_start_ms = app_scheduler_get_ms();
    bsp_motor_brake_all();
    car_sync_ir_state();
    s_stop_reason = 2U;
    app_protocol_send_stat();
}

bool app_car_arm(void)
{
    if (!app_car_is_stationary()) return false;
    s_estop_locked = false;
    app_control_reset();
    return true;
}

void app_car_set_mode(app_car_mode_t mode)
{
    if (mode != CAR_MODE_IDLE &&
        (s_estop_locked || s_mode == CAR_MODE_BRAKING ||
         bsp_track_get_cal_state() != TRACK_CAL_IDLE)) return;

    if (mode == CAR_MODE_IDLE)
    {
        if (s_mode == CAR_MODE_BRAKING) return;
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
        if (s_mode == CAR_MODE_TRACK)
        {
            s_track_elapsed_ms = (uint32_t)(app_scheduler_get_ms() - s_track_start_ms);
        }
        if (s_mode != CAR_MODE_REMOTE)
        {
            app_control_reset();
            s_remote_is_zero = true;
            s_remote_zero_start_ms = app_scheduler_get_ms();
        }
        s_remote_last_rx_ms = app_scheduler_get_ms();
        s_stop_reason = 0U;
        s_mode = CAR_MODE_REMOTE;
        car_sync_ir_state();
        return;
    }

    if (mode == CAR_MODE_TRACK)
    {
        /* 已在巡线中再次收到 MODE,2 时保持原状态，防止清零圈数与计时 */
        if (s_mode == CAR_MODE_TRACK) return;
        uint32_t now = app_scheduler_get_ms();
        app_control_reset();
        s_track_lost_cnt = 0U;
        s_track_last_error = 0;
        s_track_last_mask = 0U;
        s_track_outer_lost = false;
        s_track_lap_count = 0U;
        s_stopline_armed = false;
        s_stopline_cooldown_ms = TRACK_STOPLINE_START_SETTLE_MS;
        s_stopline_clear_ms = 0U;
        s_stopline_hit_ms = 0U;
        s_track_start_ms = now;
        s_track_lap_start_ms = now;
        s_track_elapsed_ms = 0U;
        s_track_last_lap_ms = 0U;
        s_stop_reason = 0U;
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
    uint32_t now = app_scheduler_get_ms();
    s_remote_last_rx_ms = now;

    if (speed_pct == 0 && angle_deg == 0)
    {
        app_control_set_target_wheel_mms(0, 0);
        if (s_mode == CAR_MODE_REMOTE || s_mode == CAR_MODE_TRACK)
        {
            s_remote_is_zero = true;
            s_remote_zero_start_ms = now;
            app_car_stop_with_brake();
        }
        else if (s_mode == CAR_MODE_IDLE)
        {
            /* IDLE 下收到 0,0 也同步回正前轮舵机 */
            bsp_servo_set_ratio(0);
        }
        return;
    }

    /* 急停后丢弃旧运动帧，必须显式解除；校准采样期间不允许切入行驶。 */
    if (s_estop_locked || s_mode == CAR_MODE_BRAKING ||
        bsp_track_get_cal_state() != TRACK_CAL_IDLE) return;

    if (s_mode != CAR_MODE_REMOTE)
    {
        if (s_mode == CAR_MODE_TRACK)
        {
            s_track_elapsed_ms = (uint32_t)(now - s_track_start_ms);
        }
        app_control_reset();
        s_stop_reason = 0U;
        s_mode = CAR_MODE_REMOTE;
        car_sync_ir_state();
    }

    /* 若仅打方向但速度为 0，只转前轮舵机、后轮保持静止防拖胎 */
    s_remote_is_zero = (speed_pct == 0);
    if (s_remote_is_zero)
    {
        s_remote_zero_start_ms = now;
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
            app_car_emergency_stop();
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
    if (!app_car_is_stationary()) return false;

    /* Flash 擦写期间 CPU 会短暂暂停，仅允许停车后写入。 */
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
        else if (s_estop_locked)
        {
            (void)app_car_arm();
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

    /* KEY3 锁定急停；KEY1 第一次短按仅解除，第二次才启动巡线。 */
    if (bsp_key_pop_event(BSP_KEY_3) != BSP_KEY_EVT_NONE)
    {
        app_car_emergency_stop();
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
            if (!s_remote_is_zero &&
                (uint32_t)(now - s_remote_last_rx_ms) >= MOTOR_REMOTE_TIMEOUT_MS)
            {
                /* 仅有效遥控帧续期，超时后锁定，防止迟到帧恢复旧速度。 */
                s_estop_locked = true;
                s_remote_is_zero = true;
                s_remote_zero_start_ms = now;
                app_car_stop_with_brake();
                s_stop_reason = 3U;
                app_protocol_send_stat();
                app_control_update_10ms(false);
            }
            else if (s_remote_is_zero &&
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
                /* 循迹板掉线，立即刹停保护。 */
                app_car_stop_with_brake();
                s_stop_reason = 5U;
                app_protocol_send_stat();
                app_control_update_10ms(false);
                break;
            }

            if (trk->lost)
            {
                bool in_center_gap = (s_track_last_mask == 0U) ||
                                     (((s_track_last_mask & TRACK_OUTER_SENSORS_MASK) == 0U) &&
                                      ((s_track_last_mask & TRACK_CENTER_SENSORS_MASK) != 0U)) ||
                                     (s_track_last_error > -TRACK_CENTER_GAP_ERR_MAX &&
                                      s_track_last_error < TRACK_CENTER_GAP_ERR_MAX);
                if (in_center_gap)
                {
                    /* 窄黑线位于中间 CH3/CH4 缝隙 (000[]000)：对正直行，不触发丢线保护，不沿用旧偏差画龙 */
                    s_track_lost_cnt = 0U;
                    s_track_outer_lost = false;
                    app_control_compute_track_targets(0);
                }
                else
                {
                    /* 上次在两侧传感器压线后全白：外侧丢线或前排 CH0/CH7 到后排 CH1/CH6 急弯过渡 */
                    s_track_outer_lost = true;
                    s_track_lost_cnt++;
                    if (s_track_lost_cnt >= TRACK_LOST_MAX_COUNT)
                    {
                        app_car_stop_with_brake();
                        s_stop_reason = 4U;
                        app_protocol_send_stat();
                        app_control_update_10ms(false);
                        break;
                    }
                    /* 沿用上次外侧偏差方向寻回黑线 */
                    app_control_compute_track_targets(s_track_last_error);
                }
            }
            else
            {
                s_track_lost_cnt = 0U;
                s_track_outer_lost = false;
                s_track_last_error = trk->error;
                s_track_last_mask = trk->mask;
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

static void car_track_stopline_step_1ms(void)
{
    if (s_mode != CAR_MODE_TRACK)
    {
        return;
    }

    const bsp_track_data_t *trk = bsp_track_get_data();
    if (!trk->ready)
    {
        return;
    }

    /* 同步在 1ms 步进层记录最近一次压线状态，避免 4ms 采样在 10ms 控制周期之间漏掉 CH3/CH4 过渡帧 */
    if (!trk->lost)
    {
        s_track_last_error = trk->error;
        s_track_last_mask = trk->mask;
    }

    const app_param_t *p = app_param_get();
    if (p->track_laps == 0U)
    {
        return;
    }

    bool on_stopline = ((trk->mask & TRACK_STOP_LINE_MASK) == TRACK_STOP_LINE_MASK);
    if (!s_stopline_armed)
    {
        s_stopline_hit_ms = 0U;
        if (s_stopline_cooldown_ms > 0U)
        {
            s_stopline_cooldown_ms--;
            return;
        }
        if (!on_stopline)
        {
            if (++s_stopline_clear_ms >= TRACK_STOPLINE_CLEAR_MS)
            {
                s_stopline_armed = true;
                s_stopline_clear_ms = 0U;
            }
        }
        else
        {
            s_stopline_clear_ms = 0U;
        }
        return;
    }

    if (on_stopline)
    {
        if (++s_stopline_hit_ms >= TRACK_STOPLINE_CONFIRM_MS)
        {
            uint32_t now = app_scheduler_get_ms();
            s_track_last_lap_ms = (uint32_t)(now - s_track_lap_start_ms);
            s_track_lap_start_ms = now;
            if (s_track_lap_count < TRACK_LAPS_MAX)
            {
                s_track_lap_count++;
            }
            s_stopline_armed = false;
            s_stopline_hit_ms = 0U;
            s_stopline_clear_ms = 0U;
            s_stopline_cooldown_ms = TRACK_STOPLINE_COOLDOWN_MS;

            if (s_track_lap_count >= p->track_laps)
            {
                app_car_stop_with_brake();
                s_track_elapsed_ms = (uint32_t)(now - s_track_start_ms);
                s_stop_reason = 6U;
            }
            app_protocol_send_stat();
        }
    }
    else
    {
        s_stopline_hit_ms = 0U;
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
        car_track_stopline_step_1ms();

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
            if (evt.env_failed)
            {
                app_protocol_notify_cal_failed('E');
            }
            if (evt.white_just_done)
            {
                s_manual_mos = true;
                app_protocol_notify_surface_cal_done(true, evt.white_val);
            }
            if (evt.white_failed)
            {
                app_protocol_notify_cal_failed('W');
            }
            if (evt.black_just_done)
            {
                s_manual_mos = true;
                app_protocol_notify_surface_cal_done(false, evt.black_val);
            }
            if (evt.black_failed)
            {
                app_protocol_notify_cal_failed('B');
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
