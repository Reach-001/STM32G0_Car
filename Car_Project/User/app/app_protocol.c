/**
 * @file    app_protocol.c
 * @brief   USART3 双向 ASCII 协议解析与遥测上报实现
 *
 * 设计要点:
 *   - 完全非阻塞：每主循环最多消费 32 字节，发送写入 TX 环形缓冲区。
 *   - 不依赖 nano.specs 浮点 printf/scanf，使用轻量整数/定点解析与格式化。
 *   - 防 ESP32-S3 上电 Boot 日志误触发：无换行单字节 F/B/L/R/S 需 5ms 帧尾静默确认，
 *     未知文本行静默丢弃。
 */

#include "app_protocol.h"
#include "app_car.h"
#include "app_control.h"
#include "app_param.h"
#include "app_scheduler.h"
#include "bsp_battery.h"
#include "bsp_servo.h"
#include "bsp_track.h"
#include "bsp_uart_link.h"
#include <stdio.h>
#include <string.h>

static char     s_line[UART_LINK_LINE_MAX];
static uint16_t s_line_len = 0U;
static bool     s_line_overflow = false;
static uint32_t s_last_rx_ms = 0U;

static bool is_legacy_char(char c)
{
    return (c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'S');
}

static bool parse_int32(const char *s, int32_t *out)
{
    if (s == NULL || *s == '\0' || out == NULL)
    {
        return false;
    }

    bool neg = false;
    if (*s == '-')
    {
        neg = true;
        s++;
    }
    else if (*s == '+')
    {
        s++;
    }

    if (*s < '0' || *s > '9')
    {
        return false;
    }

    const uint32_t limit = neg ? 2147483648UL : 2147483647UL;
    uint32_t val = 0UL;
    while (*s >= '0' && *s <= '9')
    {
        uint32_t digit = (uint32_t)(*s - '0');
        if (val > (limit - digit) / 10UL)
        {
            return false;
        }
        val = val * 10UL + digit;
        s++;
    }
    if (*s != '\0')
    {
        return false;
    }

    if (neg)
    {
        *out = (val == 2147483648UL) ? (-2147483647 - 1) : -(int32_t)val;
    }
    else
    {
        *out = (int32_t)val;
    }
    return true;
}

static int16_t clamp_i32_to_i16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (int16_t)v;
}

static bool parse_float(const char *s, float *out)
{
    if (s == NULL || *s == '\0' || out == NULL)
    {
        return false;
    }

    float sign = 1.0f;
    if (*s == '-')
    {
        sign = -1.0f;
        s++;
    }
    else if (*s == '+')
    {
        s++;
    }

    bool has_digit = false;
    float int_part = 0.0f;
    while (*s >= '0' && *s <= '9')
    {
        has_digit = true;
        int_part = int_part * 10.0f + (float)(*s - '0');
        s++;
    }

    float frac_part = 0.0f;
    float frac_scale = 0.1f;
    if (*s == '.')
    {
        s++;
        while (*s >= '0' && *s <= '9')
        {
            has_digit = true;
            frac_part += (float)(*s - '0') * frac_scale;
            frac_scale *= 0.1f;
            s++;
        }
    }

    if (!has_digit || *s != '\0')
    {
        return false;
    }

    *out = sign * (int_part + frac_part);
    return true;
}

static void fmt_f2(char *buf, size_t sz, float val)
{
    int32_t scaled = (int32_t)(val * 100.0f + ((val >= 0.0f) ? 0.5f : -0.5f));
    const char *neg = "";
    if (scaled < 0)
    {
        neg = "-";
        scaled = -scaled;
    }
    (void)snprintf(buf, sz, "%s%ld.%02ld", neg, (long)(scaled / 100), (long)(scaled % 100));
}

static uint8_t split_csv(char *line, char *tokens[], uint8_t max_tokens)
{
    uint8_t count = 0U;
    char *p = line;

    while (count < max_tokens)
    {
        tokens[count++] = p;
        char *comma = strchr(p, ',');
        if (comma == NULL)
        {
            break;
        }
        *comma = '\0';
        p = comma + 1;
    }
    return count;
}

static void send_pid_line(char tag, float kp, float ki, float kd)
{
    char s_kp[16], s_ki[16], s_kd[16], line[72];
    fmt_f2(s_kp, sizeof(s_kp), kp);
    fmt_f2(s_ki, sizeof(s_ki), ki);
    fmt_f2(s_kd, sizeof(s_kd), kd);
    (void)snprintf(line, sizeof(line), "PARAM,PID,%c,%s,%s,%s\r\n", tag, s_kp, s_ki, s_kd);
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_init(void)
{
    s_line_len = 0U;
    s_line_overflow = false;
    s_last_rx_ms = 0U;
}

void app_protocol_send_stat(void)
{
    const bsp_battery_info_t *bat = bsp_battery_get_info();
    const app_control_state_t *ctrl = app_control_get_state();
    const bsp_track_data_t *trk = bsp_track_get_data();
    const app_param_t *p = app_param_get();

    char line[112];
    (void)snprintf(line,
                   sizeof(line),
                   "STAT,%u,%u,%u,%u,%d,%d,%d,%d,%d,%u,%u\r\n",
                   (unsigned)app_car_get_mode(),
                   (unsigned)bat->voltage_mv,
                   (unsigned)bat->percent,
                   bat->low_alarm ? 1U : 0U,
                   (int)ctrl->meas_vl_mms,
                   (int)ctrl->meas_vr_mms,
                   (int)ctrl->target_vl_mms,
                   (int)ctrl->target_vr_mms,
                   (int)trk->error,
                   bsp_track_is_ir_active() ? 1U : 0U,
                   app_car_is_track_lost() ? 1U : 0U);
    (void)bsp_uart_link_write_str(line);
    (void)snprintf(line, sizeof(line), "SAFE,%u,%u,%u,%u,%u,%lu,%lu\r\n",
                   app_car_is_estop_locked() ? 1U : 0U,
                   (unsigned)bsp_track_get_cal_state(),
                   (unsigned)app_car_get_stop_reason(),
                   (unsigned)app_car_get_lap_count(),
                   (unsigned)p->track_laps,
                   (unsigned long)app_car_get_track_elapsed_ms(),
                   (unsigned long)app_car_get_last_lap_ms());
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_send_track(void)
{
    const bsp_track_data_t *trk = bsp_track_get_data();
    const app_param_t *p = app_param_get();

    char line[112];
    (void)snprintf(line,
                   sizeof(line),
                   "TRK,%u,%u,%u,%u,%u,%u,%u,%u,%02X,%d,%u,%u,%u\r\n",
                   (unsigned)trk->raw[0],
                   (unsigned)trk->raw[1],
                   (unsigned)trk->raw[2],
                   (unsigned)trk->raw[3],
                   (unsigned)trk->raw[4],
                   (unsigned)trk->raw[5],
                   (unsigned)trk->raw[6],
                   (unsigned)trk->raw[7],
                   (unsigned)trk->mask,
                   (int)trk->error,
                   (unsigned)p->track_threshold,
                   (unsigned)p->track_black_is_high,
                   (unsigned)p->track_diff_mode);
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_send_env(void)
{
    const bsp_track_data_t *trk = bsp_track_get_data();
    char line[80];
    (void)snprintf(line,
                   sizeof(line),
                   "ENV,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
                   (unsigned)trk->env_base[0],
                   (unsigned)trk->env_base[1],
                   (unsigned)trk->env_base[2],
                   (unsigned)trk->env_base[3],
                   (unsigned)trk->env_base[4],
                   (unsigned)trk->env_base[5],
                   (unsigned)trk->env_base[6],
                   (unsigned)trk->env_base[7]);
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_notify_env_cal_done(void)
{
    app_protocol_send_env();
    (void)bsp_uart_link_write_str("OK,CAL,ENV\r\n");
}

void app_protocol_notify_surface_cal_done(bool is_white, uint8_t val)
{
    char line[32];
    (void)snprintf(line, sizeof(line), "OK,CAL,%c,%u\r\n", is_white ? 'W' : 'B', (unsigned)val);
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_notify_th_cal_done(bool ok, uint8_t th, uint8_t min_v, uint8_t max_v)
{
    char line[48];
    if (ok)
    {
        (void)snprintf(line, sizeof(line), "OK,CAL,TH,%u,%u,%u\r\n",
                       (unsigned)th, (unsigned)min_v, (unsigned)max_v);
        (void)bsp_uart_link_write_str(line);
        app_protocol_send_track();
    }
    else
    {
        (void)bsp_uart_link_write_str("ERR,CAL,TH\r\n");
    }
}

void app_protocol_notify_cal_failed(char tag)
{
    if (tag == 'W')
    {
        (void)bsp_uart_link_write_str("ERR,CAL,W\r\n");
    }
    else if (tag == 'B')
    {
        (void)bsp_uart_link_write_str("ERR,CAL,B\r\n");
    }
    else
    {
        (void)bsp_uart_link_write_str("ERR,CAL,ENV\r\n");
    }
}

void app_protocol_send_servo(void)
{
    const app_param_t *p = app_param_get();
    char line[64];
    (void)snprintf(line,
                   sizeof(line),
                   "SRV,%u,%d,%u,%u,%u\r\n",
                   (unsigned)bsp_servo_get_pulse_us(),
                   (int)bsp_servo_get_ratio_pct(),
                   (unsigned)p->servo_left_us,
                   (unsigned)p->servo_center_us,
                   (unsigned)p->servo_right_us);
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_send_params(void)
{
    const app_param_t *p = app_param_get();
    char line[80];

    (void)snprintf(line,
                   sizeof(line),
                   "PARAM,SPD,%d,%d,%d\r\n",
                   (int)p->track_speed_mms,
                   (int)p->remote_max_speed_mms,
                   (int)p->remote_turn_speed_mms);
    (void)bsp_uart_link_write_str(line);

    send_pid_line('L', p->vel_l_kp, p->vel_l_ki, p->vel_l_kd);
    send_pid_line('R', p->vel_r_kp, p->vel_r_ki, p->vel_r_kd);
    send_pid_line('S', p->steer_kp, p->steer_ki, p->steer_kd);

    app_protocol_send_env();
    app_protocol_send_servo();

    (void)snprintf(line,
                   sizeof(line),
                   "PARAM,TRK,%u,%u,%u,%u,%u,%u\r\n",
                   (unsigned)p->track_threshold,
                   (unsigned)p->track_black_is_high,
                   (unsigned)p->track_diff_mode,
                   app_car_get_manual_mos() ? 1U : 0U,
                   (unsigned)p->telemetry_period_ms,
                   (unsigned)p->track_laps);
    (void)bsp_uart_link_write_str(line);
}

void app_protocol_send_telemetry(void)
{
    app_protocol_send_stat();
    app_protocol_send_track();
}

static void handle_line(char *line)
{
    /* 1. 兼容旧方向单字节指令 (带或不带回车) */
    if (line[1] == '\0' && is_legacy_char(line[0]))
    {
        app_car_remote_legacy(line[0]);
        return;
    }

    /* 2. 兼容 reach_car_ble_ui CSV v1: "<speed>,<angle>" */
    if ((line[0] == '-' || line[0] == '+' || (line[0] >= '0' && line[0] <= '9')) &&
        strchr(line, ',') != NULL)
    {
        char *tok[3];
        if (split_csv(line, tok, 3U) == 2U)
        {
            int32_t spd = 0, ang = 0;
            if (parse_int32(tok[0], &spd) && parse_int32(tok[1], &ang))
            {
                app_car_remote_csv(clamp_i32_to_i16(spd, -100, 100),
                                   clamp_i32_to_i16(ang, -45, 45));
            }
        }
        return;
    }

    /* 3. 扩展文本指令（供 ESP32-S3 2.8 寸屏及网页手动发送） */
    char *tok[6];
    uint8_t n = split_csv(line, tok, 6U);
    if (n == 0U)
    {
        return;
    }

    if (strcmp(tok[0], "PING") == 0)
    {
        (void)bsp_uart_link_write_str("PONG\r\n");
        return;
    }

    if (strcmp(tok[0], "HB") == 0)
    {
        /* 兼容旧桥接固件，但连接心跳不能延长运动指令有效期。 */
        return;
    }

    if (strcmp(tok[0], "ARM") == 0 && n == 1U)
    {
        (void)bsp_uart_link_write_str(app_car_arm() ? "OK,ARM\r\n" : "ERR,STOP_FIRST\r\n");
        app_protocol_send_stat();
        return;
    }

    if (strcmp(tok[0], "MODE") == 0 && n == 2U)
    {
        int32_t m = 0;
        if (parse_int32(tok[1], &m) && m >= 0 && m <= 2)
        {
            if (m != 0 && app_car_is_estop_locked())
            {
                (void)bsp_uart_link_write_str("ERR,LOCKED\r\n");
                return;
            }
            if (m != 0 && (app_car_get_mode() == CAR_MODE_BRAKING ||
                           bsp_track_get_cal_state() != TRACK_CAL_IDLE))
            {
                (void)bsp_uart_link_write_str("ERR,BUSY\r\n");
                return;
            }
            app_car_set_mode((app_car_mode_t)m);
            char resp[24];
            (void)snprintf(resp, sizeof(resp), "OK,MODE,%ld\r\n", (long)m);
            (void)bsp_uart_link_write_str(resp);
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,MODE\r\n");
        }
        return;
    }

    if (strcmp(tok[0], "MOS") == 0 && n == 2U)
    {
        int32_t v = 0;
        if (parse_int32(tok[1], &v) && (v == 0 || v == 1))
        {
            app_car_set_manual_mos(v != 0);
            char resp[24];
            (void)snprintf(resp, sizeof(resp), "OK,MOS,%ld\r\n", (long)v);
            (void)bsp_uart_link_write_str(resp);
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,MOS\r\n");
        }
        return;
    }

    if (strcmp(tok[0], "TRK") == 0 && n == 3U)
    {
        int32_t v = 0;
        app_param_t *p = app_param_get_mut();
        if (!parse_int32(tok[2], &v))
        {
            (void)bsp_uart_link_write_str("ERR,TRK\r\n");
            return;
        }
        if (strcmp(tok[1], "TH") == 0 && v >= 0 && v <= 255)
        {
            p->track_threshold = (uint8_t)v;
        }
        else if (strcmp(tok[1], "POL") == 0 && (v == 0 || v == 1))
        {
            p->track_black_is_high = (uint8_t)v;
        }
        else if (strcmp(tok[1], "DIFF") == 0 && (v == 0 || v == 1))
        {
            p->track_diff_mode = (uint8_t)v;
        }
        else if (strcmp(tok[1], "LAPS") == 0 && v >= 0 && v <= (int32_t)TRACK_LAPS_MAX)
        {
            p->track_laps = (uint8_t)v;
            app_param_sanitize(p);
            (void)bsp_uart_link_write_str("OK,TRK\r\n");
            app_protocol_send_stat();
            return;
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,TRK\r\n");
            return;
        }
        app_param_sanitize(p);
        app_car_apply_params();
        (void)bsp_uart_link_write_str("OK,TRK\r\n");
        return;
    }

    if (strcmp(tok[0], "SPD") == 0 && n == 3U)
    {
        int32_t v = 0;
        app_param_t *p = app_param_get_mut();
        if (!parse_int32(tok[2], &v))
        {
            (void)bsp_uart_link_write_str("ERR,SPD\r\n");
            return;
        }
        if (strcmp(tok[1], "TRK") == 0)
        {
            p->track_speed_mms = clamp_i32_to_i16(v, 0, SPEED_LIMIT_MAX_MMS);
        }
        else if (strcmp(tok[1], "REM") == 0)
        {
            p->remote_max_speed_mms = clamp_i32_to_i16(v, 100, SPEED_LIMIT_MAX_MMS);
        }
        else if (strcmp(tok[1], "TRN") == 0)
        {
            p->remote_turn_speed_mms = clamp_i32_to_i16(v, 100, SPEED_LIMIT_MAX_MMS);
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,SPD\r\n");
            return;
        }
        app_param_sanitize(p);
        (void)bsp_uart_link_write_str("OK,SPD\r\n");
        return;
    }

    if (strcmp(tok[0], "PID") == 0 && n == 5U)
    {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        if (!parse_float(tok[2], &kp) || !parse_float(tok[3], &ki) || !parse_float(tok[4], &kd))
        {
            (void)bsp_uart_link_write_str("ERR,PID\r\n");
            return;
        }

        app_param_t *p = app_param_get_mut();
        if (strcmp(tok[1], "V") == 0)
        {
            p->vel_l_kp = kp; p->vel_l_ki = ki; p->vel_l_kd = kd;
            p->vel_r_kp = kp; p->vel_r_ki = ki; p->vel_r_kd = kd;
        }
        else if (strcmp(tok[1], "L") == 0)
        {
            p->vel_l_kp = kp; p->vel_l_ki = ki; p->vel_l_kd = kd;
        }
        else if (strcmp(tok[1], "R") == 0)
        {
            p->vel_r_kp = kp; p->vel_r_ki = ki; p->vel_r_kd = kd;
        }
        else if (strcmp(tok[1], "S") == 0)
        {
            p->steer_kp = kp; p->steer_ki = ki; p->steer_kd = kd;
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,PID\r\n");
            return;
        }
        app_param_sanitize(p);
        (void)bsp_uart_link_write_str("OK,PID\r\n");
        return;
    }

    if (strcmp(tok[0], "TEL") == 0 && n == 2U)
    {
        int32_t ms = 0;
        if (parse_int32(tok[1], &ms) && ms >= 0 && ms <= (int32_t)TELEMETRY_MAX_PERIOD_MS)
        {
            app_param_t *p = app_param_get_mut();
            p->telemetry_period_ms = (uint16_t)ms;
            app_param_sanitize(p);
            app_car_apply_params();
            char resp[24];
            (void)snprintf(resp, sizeof(resp), "OK,TEL,%u\r\n", (unsigned)p->telemetry_period_ms);
            (void)bsp_uart_link_write_str(resp);
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,TEL\r\n");
        }
        return;
    }

    if ((strcmp(tok[0], "CAL") == 0 || strcmp(tok[0], "SRV") == 0 ||
         strcmp(tok[0], "SAVE") == 0 || strcmp(tok[0], "RESET") == 0) &&
        !app_car_is_stationary())
    {
        (void)bsp_uart_link_write_str("ERR,STOP_FIRST\r\n");
        return;
    }

    if (strcmp(tok[0], "CAL") == 0 && n == 2U)
    {
        if (strcmp(tok[1], "ENV") == 0)
        {
            if (!bsp_track_start_env_cal())
            {
                (void)bsp_uart_link_write_str("ERR,CAL,ENV\r\n");
            }
        }
        else if (strcmp(tok[1], "WHITE") == 0)
        {
            app_car_set_manual_mos(true);
            if (!bsp_track_start_white_cal())
            {
                (void)bsp_uart_link_write_str("ERR,CAL,W\r\n");
            }
        }
        else if (strcmp(tok[1], "BLACK") == 0)
        {
            app_car_set_manual_mos(true);
            if (!bsp_track_start_black_cal())
            {
                (void)bsp_uart_link_write_str("ERR,CAL,B\r\n");
            }
        }
        else if (strcmp(tok[1], "CLEAR") == 0)
        {
            app_param_t *p = app_param_get_mut();
            memset(p->track_env_base, 0, sizeof(p->track_env_base));
            bsp_track_clear_env_base();
            app_protocol_send_env();
            (void)bsp_uart_link_write_str("OK,CAL,CLR\r\n");
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,CAL\r\n");
        }
        return;
    }

    if (strcmp(tok[0], "SRV") == 0 && n >= 2U)
    {
        if (strcmp(tok[1], "US") == 0 && n == 3U)
        {
            int32_t us = 0;
            if (parse_int32(tok[2], &us) &&
                us >= (int32_t)SERVO_PULSE_MIN_US && us <= (int32_t)SERVO_PULSE_MAX_US)
            {
                bsp_servo_set_pulse_us((uint16_t)us);
                app_protocol_send_servo();
            }
            else
            {
                (void)bsp_uart_link_write_str("ERR,SRV\r\n");
            }
            return;
        }
        if (strcmp(tok[1], "ANG") == 0 && n == 3U)
        {
            int32_t pct = 0;
            if (parse_int32(tok[2], &pct) && pct >= -100 && pct <= 100)
            {
                bsp_servo_set_ratio((int16_t)pct);
                app_protocol_send_servo();
            }
            else
            {
                (void)bsp_uart_link_write_str("ERR,SRV\r\n");
            }
            return;
        }
        if (strcmp(tok[1], "CAL") == 0 && n == 3U)
        {
            app_param_t *p = app_param_get_mut();
            uint16_t cur = bsp_servo_get_pulse_us();
            char tag = tok[2][0];
            if (tok[2][1] == '\0' && (tag == 'L' || tag == 'C' || tag == 'R'))
            {
                uint16_t left = tag == 'L' ? cur : p->servo_left_us;
                uint16_t center = tag == 'C' ? cur : p->servo_center_us;
                uint16_t right = tag == 'R' ? cur : p->servo_right_us;
                int32_t dl = (int32_t)left - center;
                int32_t dr = (int32_t)right - center;
                if (!((dl >= 50 && dr <= -50) || (dl <= -50 && dr >= 50)))
                {
                    (void)bsp_uart_link_write_str("ERR,SRV,CAL\r\n");
                    return;
                }
                if (tag == 'L')      p->servo_left_us = cur;
                else if (tag == 'C') p->servo_center_us = cur;
                else                 p->servo_right_us = cur;

                app_param_sanitize(p);
                app_car_apply_params();
                app_protocol_send_servo();
                char resp[24];
                (void)snprintf(resp, sizeof(resp), "OK,SRV,CAL,%c\r\n", tag);
                (void)bsp_uart_link_write_str(resp);
            }
            else
            {
                (void)bsp_uart_link_write_str("ERR,SRV\r\n");
            }
            return;
        }
        if (strcmp(tok[1], "OFF") == 0 && n == 2U)
        {
            bsp_servo_disable();
            (void)bsp_uart_link_write_str("OK,SRV,OFF\r\n");
            return;
        }
        (void)bsp_uart_link_write_str("ERR,SRV\r\n");
        return;
    }

    if (strcmp(tok[0], "GET") == 0 && n == 2U)
    {
        if (strcmp(tok[1], "STAT") == 0)
        {
            app_protocol_send_stat();
        }
        else if (strcmp(tok[1], "TRK") == 0)
        {
            app_protocol_send_track();
        }
        else if (strcmp(tok[1], "ENV") == 0)
        {
            app_protocol_send_env();
        }
        else if (strcmp(tok[1], "SRV") == 0)
        {
            app_protocol_send_servo();
        }
        else if (strcmp(tok[1], "PARAM") == 0)
        {
            app_protocol_send_params();
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,GET\r\n");
        }
        return;
    }

    if (strcmp(tok[0], "SAVE") == 0 && n == 1U)
    {
        if (app_car_save_params_safe())
        {
            (void)bsp_uart_link_write_str("OK,SAVE\r\n");
        }
        else
        {
            (void)bsp_uart_link_write_str("ERR,SAVE\r\n");
        }
        return;
    }

    if (strcmp(tok[0], "RESET") == 0 && n == 2U && strcmp(tok[1], "PARAM") == 0)
    {
        /* 恢复控制参数时保留机械限位、红外环境值和阈值。 */
        app_param_t old = *app_param_get();
        app_param_load_defaults();
        app_param_t *p = app_param_get_mut();
        p->servo_left_us = old.servo_left_us;
        p->servo_center_us = old.servo_center_us;
        p->servo_right_us = old.servo_right_us;
        p->track_threshold = old.track_threshold;
        p->track_black_is_high = old.track_black_is_high;
        p->track_diff_mode = old.track_diff_mode;
        memcpy(p->track_env_base, old.track_env_base, sizeof(p->track_env_base));
        app_car_apply_params();
        (void)bsp_uart_link_write_str("OK,RESET\r\n");
        app_protocol_send_params();
        return;
    }

    /* 未识别文本行（如 ESP32 启动日志）静默丢弃，避免回显死循环 */
}

void app_protocol_poll(void)
{
    uint8_t byte = 0U;
    uint8_t budget = 32U;

    while ((budget-- > 0U) && bsp_uart_link_read_byte(&byte))
    {
        s_last_rx_ms = app_scheduler_get_ms();

        if (byte == '\r' || byte == '\n')
        {
            if (s_line_len > 0U && !s_line_overflow)
            {
                s_line[s_line_len] = '\0';
                handle_line(s_line);
            }
            s_line_len = 0U;
            s_line_overflow = false;
            continue;
        }

        if (byte >= 0x20U && byte <= 0x7EU)
        {
            if (s_line_len < (UART_LINK_LINE_MAX - 1U))
            {
                s_line[s_line_len++] = (char)byte;
            }
            else
            {
                s_line_overflow = true;
            }
        }
    }

    /* 无换行单字节旧方向指令 F/B/L/R/S：静默 5ms 确认非多字节日志后立即执行 */
    if (s_line_len == 1U && !s_line_overflow && is_legacy_char(s_line[0]))
    {
        if ((uint32_t)(app_scheduler_get_ms() - s_last_rx_ms) >= UART_LINK_LEGACY_IDLE_MS)
        {
            char cmd = s_line[0];
            s_line_len = 0U;
            app_car_remote_legacy(cmd);
        }
    }
}
