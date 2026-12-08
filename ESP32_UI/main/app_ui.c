/**
 * @file    app_ui.c
 * @brief   清新薄荷绿 320x240 横屏 LVGL 9 中文界面实现
 *
 * 丝滑优化策略:
 *   1. Core 1 独占 LVGL 渲染，Core 0 负责 BLE + UART0，互不抢占。
 *   2. 4 个页面启动时预建，切换仅切隐藏标志，零动态内存抖动。
 *   3. 扁平 1px 描边清新卡片（无昂贵软件阴影/模糊），单帧 CPU 渲染 < 2ms。
 *   4. 遥测数据脏检查（值变化才更新控件），空闲时 0 刷屏带宽；触摸与滑条保持 60FPS。
 *   5. 4-bit 抗锯齿中文子集字库 + Montserrat fallback，兼顾清晰度与极致速度。
 */

#include "app_ui.h"
#include "app_car_state.h"
#include "app_uart_stm32.h"
#include "app_web_server.h"
#include "board_pins.h"
#include "bsp_display.h"
#include "bsp_touch.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "ui_font_cn.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "app_ui";

/* 清新薄荷绿配色（与 reach_car_ble_ui 一致） */
#define C_BG            lv_color_hex(0xF1F7F3)
#define C_CARD          lv_color_hex(0xFFFFFF)
#define C_BORDER        lv_color_hex(0xD3E5DA)
#define C_MINT          lv_color_hex(0x1B9C73)
#define C_MINT_DARK     lv_color_hex(0x137A59)
#define C_MINT_SOFT     lv_color_hex(0xE1F4EC)
#define C_BLUE          lv_color_hex(0x2F7CF6)
#define C_BLUE_SOFT     lv_color_hex(0xE5F0FF)
#define C_RED           lv_color_hex(0xE04F47)
#define C_RED_SOFT      lv_color_hex(0xFDEAE8)
#define C_AMBER         lv_color_hex(0xE59A1A)
#define C_TEXT          lv_color_hex(0x153226)
#define C_MUTED         lv_color_hex(0x5E7A6D)
#define C_TRACK_BG      lv_color_hex(0xE6EFEA)

/* 顶栏与导航 */
static lv_obj_t *s_mode_pill = NULL;
static lv_obj_t *s_mode_lbl = NULL;
static lv_obj_t *s_stm_dot = NULL;
static lv_obj_t *s_ble_lbl = NULL;
static lv_obj_t *s_bat_txt = NULL;
static lv_obj_t *s_bat_body = NULL;
static lv_obj_t *s_bat_nub = NULL;
static lv_obj_t *s_bat_fill = NULL;

static lv_obj_t *s_pages[5] = {NULL};
static lv_obj_t *s_nav_btns[5] = {NULL};
static lv_obj_t *s_nav_lbls[5] = {NULL};
static uint8_t   s_active_page = 0;

/* 轻提示 Toast */
static lv_obj_t *s_toast_box = NULL;
static lv_obj_t *s_toast_lbl = NULL;
static uint32_t  s_last_toast_seq = 0;
static int64_t   s_toast_hide_us = 0;

/* Page 0: 仪表 */
static lv_obj_t *s_home_vl_lbl = NULL;
static lv_obj_t *s_home_vr_lbl = NULL;
static lv_obj_t *s_home_tgt_lbl = NULL;
static lv_obj_t *s_home_vl_bar = NULL;
static lv_obj_t *s_home_vr_bar = NULL;
static lv_obj_t *s_home_err_bar = NULL;
static lv_obj_t *s_home_err_lbl = NULL;
static lv_obj_t *s_home_time_lbl = NULL;
static lv_obj_t *s_home_lap_lbl = NULL;
static lv_obj_t *s_home_track_btn = NULL;
static lv_obj_t *s_home_track_lbl = NULL;
static lv_obj_t *s_home_aux_btn = NULL;
static lv_obj_t *s_home_aux_lbl = NULL;

/* Page 1: 循迹监测 */
static lv_obj_t *s_trk_bars[8] = {NULL};
static lv_obj_t *s_trk_dots[8] = {NULL};
static lv_obj_t *s_trk_th_line = NULL;
static lv_obj_t *s_trk_info_lbl = NULL;
static lv_obj_t *s_trk_pol_btn = NULL;
static lv_obj_t *s_trk_pol_lbl = NULL;
static lv_obj_t *s_trk_th_slider = NULL;
static lv_obj_t *s_trk_th_val_lbl = NULL;
static bool      s_dragging_th = false;
static int64_t   s_last_th_send_us = 0;

/* 红外自动校准子页（覆盖主内容区 y=28..203） */
static lv_obj_t *s_cal_page = NULL;
static bool      s_cal_visible = false;
static bool      s_page_inited = false;
static lv_obj_t *s_cal_status_lbl = NULL;
static lv_obj_t *s_cal_th_lbl = NULL;
static lv_obj_t *s_cal_bars[8] = {NULL};
static lv_obj_t *s_cal_raw_lbls[8] = {NULL};
static lv_obj_t *s_cal_env_lbls[8] = {NULL};

/* Page 2: 舵机三点校准 */
static lv_obj_t *s_srv_cur_lbl = NULL;
static lv_obj_t *s_srv_slider = NULL;
static lv_obj_t *s_srv_l_lbl = NULL;
static lv_obj_t *s_srv_c_lbl = NULL;
static lv_obj_t *s_srv_r_lbl = NULL;
static bool      s_dragging_srv = false;
static int64_t   s_last_srv_send_us = 0;

/* Page 3: 调参 */
static uint8_t   s_tune_tab = 0; /* 0=速度, 1=左PID, 2=右PID, 3=转向 */
static lv_obj_t *s_tune_tab_btns[4] = {NULL};
static lv_obj_t *s_tune_tab_lbls[4] = {NULL};
static lv_obj_t *s_tune_row_name[3] = {NULL};
static lv_obj_t *s_tune_row_val[3] = {NULL};
static lv_obj_t *s_tune_row_minus[3] = {NULL};
static lv_obj_t *s_tune_row_plus[3] = {NULL};
static lv_obj_t *s_tune_copy_btn = NULL;

/* Page 4: 系统 */
static lv_obj_t *s_sys_ble_lbl = NULL;
static lv_obj_t *s_sys_pkt_lbl = NULL;
static lv_obj_t *s_sys_bat_lbl = NULL;
static lv_obj_t *s_sys_bl_lbl = NULL;
static lv_obj_t *s_sys_tel_btns[3] = {NULL};
static lv_obj_t *s_sys_tel_lbls[3] = {NULL};

/* Wi-Fi 热点设置子页（单输入框 + 5列超大按键分页键盘） */
static lv_obj_t *s_wifi_page = NULL;
static lv_obj_t *s_wifi_tab_btns[2] = {NULL};
static lv_obj_t *s_wifi_tab_lbls[2] = {NULL};
static lv_obj_t *s_wifi_ta = NULL;
static lv_obj_t *s_wifi_kb_mtx = NULL;
static uint8_t   s_wifi_field = 0;   /* 0=改名称, 1=改密码 */
static uint8_t   s_wifi_kb_mode = 0; /* 0=123, 1=a-m, 2=n-z, 3=A-M, 4=N-Z */
static char      s_wifi_edit_ssid[33];
static char      s_wifi_edit_pass[65];

/* 扫码连接二维码子页（支持 Wi-Fi 自动连接码 + 网页地址码） */
static lv_obj_t *s_qr_page = NULL;
static lv_obj_t *s_qr_obj = NULL;
static lv_obj_t *s_qr_info_lbl = NULL;
static lv_obj_t *s_qr_tab_btns[2] = {NULL};
static lv_obj_t *s_qr_tab_lbls[2] = {NULL};
static uint8_t   s_qr_mode = 0; /* 0=Wi-Fi连接码, 1=网页地址码 */

/* 本地缓存快照 */
static car_state_t s_ui_cache;
static bool        s_cache_valid = false;
static uint8_t     s_blink_tick = 0;

/* ----------------- 通用样式辅助 ----------------- */
static lv_obj_t *create_card(lv_obj_t *parent, int32_t x, int32_t y, int32_t w, int32_t h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, C_CARD, 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, C_BORDER, 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 10, 0);
    lv_obj_set_style_pad_all(card, 0, 0);
    lv_obj_set_style_shadow_width(card, 0, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    return card;
}

static lv_obj_t *create_btn(lv_obj_t *parent,
                            int32_t x,
                            int32_t y,
                            int32_t w,
                            int32_t h,
                            lv_color_t bg,
                            lv_color_t fg,
                            const char *text,
                            const lv_font_t *font,
                            lv_event_cb_t cb,
                            void *user_data,
                            lv_obj_t **out_lbl)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_bg_color(btn, bg, 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn, 9, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_border_width(btn, 0, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_set_ext_click_area(btn, 4);
    if (cb != NULL)
    {
        lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    }

    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, fg, 0);
    lv_obj_set_style_text_font(lbl, font, 0);
    lv_obj_center(lbl);
    if (out_lbl != NULL)
    {
        *out_lbl = lbl;
    }
    return btn;
}

static void show_toast(const char *msg)
{
    lv_label_set_text(s_toast_lbl, msg);
    lv_obj_remove_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
    s_toast_hide_us = esp_timer_get_time() + 3500000LL;
    lv_obj_move_foreground(s_toast_box);
}

static lv_obj_t *s_confirm_box;
static bool ui_stationary(void)
{
    car_state_t st;
    app_car_state_snapshot(&st);
    if (!st.stm32_online || st.stat_last_rx_us == 0 ||
        esp_timer_get_time() - st.stat_last_rx_us > 2500000LL)
    {
        show_toast("主控未连接，请检查供电与串口");
        return false;
    }
    if (st.mode != 0 || st.cal_state != 0 || st.vl_mms <= -25 || st.vl_mms >= 25 ||
        st.vr_mms <= -25 || st.vr_mms >= 25)
    {
        show_toast("请先停车或等待校准完成");
        return false;
    }
    return true;
}

static void confirm_cb(lv_event_t *e)
{
    int action = (int)(intptr_t)lv_event_get_user_data(e);
    lv_obj_delete(s_confirm_box);
    s_confirm_box = NULL;
    if (action && ui_stationary())
        app_uart_stm32_send_fmt(action == 1 ? "RESET,PARAM\r\n" : "ARM\r\n");
}

static void confirm_action(int action)
{
    if (s_confirm_box || !ui_stationary()) return;
    s_confirm_box = create_card(lv_screen_active(), 6, 32, 308, 166);
    lv_obj_t *label = lv_label_create(s_confirm_box);
    lv_obj_set_pos(label, 10, 12);
    lv_obj_set_width(label, 288);
    lv_obj_set_style_text_font(label, &ui_font_cn_14, 0);
    lv_label_set_text(label, action == 1 ?
        "恢复速度与PID？\n保留红外与舵机校准。\n恢复后需保存才会断电保留。" :
        "解除急停？\n车辆保持停止。\n需要重新操作才会启动。" );
    create_btn(s_confirm_box, 10, 115, 138, 36, C_MINT_SOFT, C_TEXT,
               "取消", &ui_font_cn_14, confirm_cb, (void *)(intptr_t)0, NULL);
    create_btn(s_confirm_box, 158, 115, 138, 36, C_MINT, lv_color_white(),
               "确认", &ui_font_cn_14, confirm_cb, (void *)(intptr_t)action, NULL);
}

/* ----------------- 页面切换与红外自动电源管理 ----------------- */
static void set_cal_page_visible(bool visible)
{
    s_cal_visible = visible;
    if (visible)
    {
        lv_obj_add_flag(s_pages[1], LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_cal_page, LV_OBJ_FLAG_HIDDEN);
        app_uart_stm32_send_fmt("MOS,1\r\n");
        app_uart_stm32_send_fmt("GET,ENV\r\n");
    }
    else
    {
        lv_obj_add_flag(s_cal_page, LV_OBJ_FLAG_HIDDEN);
        if (s_active_page == 1)
        {
            lv_obj_remove_flag(s_pages[1], LV_OBJ_FLAG_HIDDEN);
        }
    }
    s_cache_valid = false;
}

static void select_page(uint8_t idx)
{
    if (idx >= 5) return;
    bool was_ir_view = s_page_inited && (s_active_page == 1 || s_cal_visible);

    if (s_cal_page != NULL)
    {
        lv_obj_add_flag(s_cal_page, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_wifi_page != NULL)
    {
        lv_obj_add_flag(s_wifi_page, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_qr_page != NULL)
    {
        lv_obj_add_flag(s_qr_page, LV_OBJ_FLAG_HIDDEN);
    }
    s_cal_visible = false;
    s_active_page = idx;

    for (uint8_t i = 0; i < 5; i++)
    {
        if (i == idx)
        {
            lv_obj_remove_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(s_nav_btns[i], C_MINT, 0);
            lv_obj_set_style_text_color(s_nav_lbls[i], lv_color_white(), 0);
        }
        else
        {
            lv_obj_add_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(s_nav_btns[i], C_MINT_SOFT, 0);
            lv_obj_set_style_text_color(s_nav_lbls[i], C_TEXT, 0);
        }
    }
    s_cache_valid = false;

    if (idx == 1)
    {
        /* 进入循迹页自动打开红外补光并同步环境底噪，无需手动开关 */
        app_uart_stm32_send_fmt("MOS,1\r\n");
        app_uart_stm32_send_fmt("GET,ENV\r\n");
    }
    else if (was_ir_view)
    {
        /* 离开循迹/校准页时清除手动红外校准开关（巡线模式下 STM32 仍会保持红外常亮，停机后自动熄灭） */
        app_uart_stm32_send_fmt("MOS,0\r\n");
    }

    if (idx == 2)
    {
        app_uart_stm32_send_fmt("GET,SRV\r\n");
    }
    else if (idx == 3)
    {
        app_uart_stm32_send_fmt("GET,PARAM\r\n");
    }
    s_page_inited = true;
}

static void nav_btn_cb(lv_event_t *e)
{
    uint8_t idx = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    select_page(idx);
}

/* ----------------- Page 0 回调 ----------------- */
static void home_mode_cb(lv_event_t *e)
{
    int mode = (int)(intptr_t)lv_event_get_user_data(e);
    if (mode == -1)
    {
        if (s_confirm_box) { lv_obj_delete(s_confirm_box); s_confirm_box = NULL; }
        app_uart_stm32_send_fmt("S\r\n");
        show_toast("已发送急停请求");
    }
    else if (mode == -2)
    {
        car_state_t st;
        app_car_state_snapshot(&st);
        if (st.estop_locked)
        {
            confirm_action(2);
        }
        else
        {
            app_uart_stm32_send_fmt("MODE,0\r\n");
        }
    }
    else
    {
        car_state_t st;
        app_car_state_snapshot(&st);
        if (mode == 2 && st.mode == 2)
        {
            /* 巡线中再次点击主按钮：正常刹停回待机，不锁急停 */
            app_uart_stm32_send_fmt("MODE,0\r\n");
            return;
        }
        if (mode != 0 && (!st.stm32_online || !st.safety_known || st.estop_locked || st.cal_state != 0))
        {
            show_toast("请检查主控并解除急停");
            return;
        }
        app_uart_stm32_send_fmt("MODE,%d\r\n", mode);
    }
}

/* ----------------- Page 1 循迹监测 & 红外校准回调 ----------------- */
static void trk_pol_cb(lv_event_t *e)
{
    (void)e;
    car_state_t st;
    app_car_state_snapshot(&st);
    int next = st.track_pol ? 0 : 1;
    app_car_state_lock();
    app_car_state_mut_locked()->track_pol = (uint8_t)next;
    app_car_state_unlock();
    app_uart_stm32_send_fmt("TRK,POL,%d\r\n", next);
}

static void trk_open_cal_cb(lv_event_t *e)
{
    (void)e;
    set_cal_page_visible(true);
}

static void cal_back_cb(lv_event_t *e)
{
    (void)e;
    set_cal_page_visible(false);
}

static void cal_action_cb(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (!ui_stationary()) return;
    if (act == 0)
    {
        /* 自动关灯采环境均值并扣除 */
        app_car_state_lock();
        car_state_t *st = app_car_state_mut_locked();
        st->env_cal_active = true;
        st->env_cal_start_us = esp_timer_get_time();
        app_car_state_unlock();
        app_uart_stm32_send_fmt("CAL,ENV\r\n");
        show_toast("自动采环境中...");
    }
    else if (act == 1)
    {
        /* 传感器放到白底记录白底值 */
        app_uart_stm32_send_fmt("CAL,WHITE\r\n");
    }
    else if (act == 2)
    {
        /* 传感器放到黑底/黑线记录黑底值 */
        app_uart_stm32_send_fmt("CAL,BLACK\r\n");
    }
    else if (act == 3)
    {
        /* 保存环境底噪 + 阈值到 STM32 Flash */
        app_uart_stm32_send_fmt("SAVE\r\n");
    }
}

static void update_th_visual(uint8_t th)
{
    char buf[8];
    snprintf(buf, sizeof(buf), "%u", (unsigned)th);
    lv_label_set_text(s_trk_th_val_lbl, buf);

    /* 柱状图区域 y=20..72 (高度 52px), 0 在底部 y=72, 255 在顶部 y=20 */
    int32_t line_y = 72 - ((int32_t)th * 52) / 255;
    lv_obj_set_y(s_trk_th_line, line_y);
}

static void apply_threshold_value(int val, bool force_send)
{
    if (val < 0) val = 0;
    if (val > 255) val = 255;

    app_car_state_lock();
    app_car_state_mut_locked()->track_th = (uint8_t)val;
    app_car_state_unlock();

    update_th_visual((uint8_t)val);

    int64_t now = esp_timer_get_time();
    if (force_send || (now - s_last_th_send_us) >= 60000LL)
    {
        s_last_th_send_us = now;
        app_uart_stm32_send_fmt("TRK,TH,%d\r\n", val);
    }
}

static void trk_th_slider_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    int val = lv_slider_get_value(s_trk_th_slider);
    if (code == LV_EVENT_PRESSED)
    {
        s_dragging_th = true;
    }
    else if (code == LV_EVENT_VALUE_CHANGED)
    {
        apply_threshold_value(val, false);
    }
    else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST)
    {
        s_dragging_th = false;
        apply_threshold_value(val, true);
    }
}

static void trk_th_step_cb(lv_event_t *e)
{
    int delta = (int)(intptr_t)lv_event_get_user_data(e);
    int cur = lv_slider_get_value(s_trk_th_slider) + delta;
    if (cur < 0) cur = 0;
    if (cur > 255) cur = 255;
    lv_slider_set_value(s_trk_th_slider, cur, LV_ANIM_OFF);
    apply_threshold_value(cur, true);
}

/* ----------------- Page 2 舵机三点校准回调 ----------------- */
/* 实机舵机脉宽大为左、脉宽小为右：滑条 pos 0..2000 对应 2500us(左)..500us(右) */
static inline int srv_pos_to_us(int pos)
{
    int us = 2500 - pos;
    if (us < 500)  us = 500;
    if (us > 2500) us = 2500;
    return us;
}

static inline int srv_us_to_pos(int us)
{
    int pos = 2500 - us;
    if (pos < 0)    pos = 0;
    if (pos > 2000) pos = 2000;
    return pos;
}

static void apply_servo_pulse(int us, bool force_send)
{
    if (!ui_stationary()) return;
    if (us < 500)  us = 500;
    if (us > 2500) us = 2500;

    app_car_state_lock();
    app_car_state_mut_locked()->servo_pulse_us = (uint16_t)us;
    app_car_state_unlock();

    char buf[28];
    snprintf(buf, sizeof(buf), "%dus", us);
    lv_label_set_text(s_srv_cur_lbl, buf);

    int64_t now = esp_timer_get_time();
    if (force_send || (now - s_last_srv_send_us) >= 50000LL)
    {
        s_last_srv_send_us = now;
        app_uart_stm32_send_fmt("SRV,US,%d\r\n", us);
    }
}

static void srv_slider_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    int us = srv_pos_to_us(lv_slider_get_value(s_srv_slider));
    if (code == LV_EVENT_PRESSED)
    {
        s_dragging_srv = true;
    }
    else if (code == LV_EVENT_VALUE_CHANGED)
    {
        apply_servo_pulse(us, false);
    }
    else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST)
    {
        s_dragging_srv = false;
        apply_servo_pulse(us, true);
    }
}

static void srv_step_cb(lv_event_t *e)
{
    /* delta < 0 向左微调 (pos 减小 -> us 增大), delta > 0 向右微调 (pos 增大 -> us 减小) */
    int delta = (int)(intptr_t)lv_event_get_user_data(e);
    int pos = lv_slider_get_value(s_srv_slider) + delta;
    if (pos < 0)    pos = 0;
    if (pos > 2000) pos = 2000;
    lv_slider_set_value(s_srv_slider, pos, LV_ANIM_OFF);
    apply_servo_pulse(srv_pos_to_us(pos), true);
}

static void srv_cal_cb(lv_event_t *e)
{
    char which = (char)(intptr_t)lv_event_get_user_data(e);
    if (!ui_stationary()) return;
    app_uart_stm32_send_fmt("SRV,CAL,%c\r\n", which);
}

static void srv_test_cb(lv_event_t *e)
{
    int ang = (int)(intptr_t)lv_event_get_user_data(e);
    if (!ui_stationary()) return;
    if (ang == 999)
    {
        app_uart_stm32_send_fmt("SAVE\r\n");
    }
    else
    {
        app_uart_stm32_send_fmt("SRV,ANG,%d\r\n", ang);
    }
}

/* ----------------- Page 3 调参回调 ----------------- */
static void refresh_tune_labels(const car_state_t *st)
{
    static const char *names[4][3] = {
        { "巡线速度", "遥控上限", "巡线圈数" },
        { "左轮 Kp",  "左轮 Ki",  "左轮 Kd"  },
        { "右轮 Kp",  "右轮 Ki",  "右轮 Kd"  },
        { "转向 Kp",  "转向 Ki",  "转向 Kd"  },
    };
    char vbuf[24];

    for (int i = 0; i < 3; i++)
    {
        lv_obj_t *row_objs[4] = {
            s_tune_row_name[i], s_tune_row_minus[i], s_tune_row_val[i], s_tune_row_plus[i]
        };
        for (int k = 0; k < 4; k++)
        {
            if (row_objs[k] == NULL) continue;
            lv_obj_remove_flag(row_objs[k], LV_OBJ_FLAG_HIDDEN);
        }

        lv_label_set_text(s_tune_row_name[i], names[s_tune_tab][i]);
        if (s_tune_tab == 0)
        {
            if (i == 2)
            {
                if (st->track_laps == 0) snprintf(vbuf, sizeof(vbuf), "不限");
                else                     snprintf(vbuf, sizeof(vbuf), "%u 圈", (unsigned)st->track_laps);
            }
            else
            {
                int val = (i == 0) ? st->track_speed_mms : st->remote_max_mms;
                snprintf(vbuf, sizeof(vbuf), "%d mm/s", val);
            }
        }
        else
        {
            const float *pid = (s_tune_tab == 1) ? st->pid_l : (s_tune_tab == 2) ? st->pid_r : st->pid_s;
            snprintf(vbuf, sizeof(vbuf), "%.2f", pid[i]);
        }
        lv_label_set_text(s_tune_row_val[i], vbuf);
    }
}

static void select_tune_tab(uint8_t tab)
{
    s_tune_tab = tab;
    for (uint8_t i = 0; i < 4; i++)
    {
        lv_obj_set_style_bg_color(s_tune_tab_btns[i], (i == tab) ? C_MINT : C_MINT_SOFT, 0);
        lv_obj_set_style_text_color(s_tune_tab_lbls[i], (i == tab) ? lv_color_white() : C_TEXT, 0);
    }
    if (s_tune_copy_btn != NULL)
    {
        /* 仅在左/右轮 PID 页显示「左->右」复制按钮，避免在速度/转向页产生歧义 */
        if (tab == 1 || tab == 2) lv_obj_remove_flag(s_tune_copy_btn, LV_OBJ_FLAG_HIDDEN);
        else                      lv_obj_add_flag(s_tune_copy_btn, LV_OBJ_FLAG_HIDDEN);
    }
    car_state_t st;
    app_car_state_snapshot(&st);
    refresh_tune_labels(&st);
}

static void tune_tab_cb(lv_event_t *e)
{
    uint8_t tab = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    select_tune_tab(tab);
}

static void tune_step_cb(lv_event_t *e)
{
    if (!ui_stationary()) return;
    int packed = (int)(intptr_t)lv_event_get_user_data(e);
    int row = packed / 10;
    int dir = (packed % 10 == 1) ? 1 : -1;

    app_car_state_lock();
    car_state_t *st = app_car_state_mut_locked();

    if (s_tune_tab == 0)
    {
        if (row == 2)
        {
            int v = (int)st->track_laps + dir;
            if (v < 0) v = 0;
            if (v > 99) v = 99;
            st->track_laps = (uint8_t)v;
            st->track_laps_edit_us = esp_timer_get_time();
            app_car_state_unlock();
            app_uart_stm32_send_fmt("TRK,LAPS,%d\r\n", v);
        }
        else
        {
            int16_t *field = (row == 0) ? &st->track_speed_mms : &st->remote_max_mms;
            int v = (int)(*field) + dir * 20;
            int lo = (row == 0) ? 0 : 100;
            if (v < lo) v = lo;
            if (v > 1100) v = 1100;
            *field = (int16_t)v;

            const char *tag = (row == 0) ? "TRK" : "REM";
            app_car_state_unlock();
            app_uart_stm32_send_fmt("SPD,%s,%d\r\n", tag, v);
        }
    }
    else
    {
        float *pid = (s_tune_tab == 1) ? st->pid_l : (s_tune_tab == 2) ? st->pid_r : st->pid_s;
        static const float steps[3] = { 0.10f, 0.05f, 0.02f };
        /* 与 STM32 app_param_sanitize() 上限保持严格一致 */
        static const float vel_max[3]   = { 50.0f, 20.0f, 20.0f };
        static const float steer_max[3] = { 50.0f, 10.0f, 30.0f };
        float hi = (s_tune_tab == 3) ? steer_max[row] : vel_max[row];
        float v = pid[row] + (float)dir * steps[row];
        if (v < 0.0f) v = 0.0f;
        if (v > hi) v = hi;
        pid[row] = roundf(v * 100.0f) / 100.0f;

        float kp = pid[0], ki = pid[1], kd = pid[2];
        char tag = (s_tune_tab == 1) ? 'L' : (s_tune_tab == 2) ? 'R' : 'S';
        app_car_state_unlock();
        app_uart_stm32_send_fmt("PID,%c,%.2f,%.2f,%.2f\r\n", tag, kp, ki, kd);
    }

    car_state_t snap;
    app_car_state_snapshot(&snap);
    refresh_tune_labels(&snap);
}

static void tune_action_cb(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == 0)
    {
        app_uart_stm32_send_fmt("GET,PARAM\r\n");
    }
    else if (act == 1)
    {
        car_state_t st;
        app_car_state_snapshot(&st);
        app_car_state_lock();
        memcpy(app_car_state_mut_locked()->pid_r, st.pid_l, sizeof(st.pid_l));
        app_car_state_unlock();
        app_uart_stm32_send_fmt("PID,R,%.2f,%.2f,%.2f\r\n", st.pid_l[0], st.pid_l[1], st.pid_l[2]);
        show_toast("已复制左PID到右");
    }
    else if (act == 2)
    {
        if (!ui_stationary()) return;
        app_uart_stm32_send_fmt("SAVE\r\n");
    }
}

/* ----------------- Page 3 系统回调 ----------------- */
static void sys_bl_slider_cb(lv_event_t *e)
{
    lv_obj_t *sl = lv_event_get_target(e);
    int pct = lv_slider_get_value(sl);
    bsp_display_set_backlight((uint8_t)pct);
    char buf[12];
    snprintf(buf, sizeof(buf), "%d%%", pct);
    lv_label_set_text(s_sys_bl_lbl, buf);
}

static void sys_tel_cb(lv_event_t *e)
{
    int ms = (int)(intptr_t)lv_event_get_user_data(e);
    app_car_state_lock();
    app_car_state_mut_locked()->tel_period_ms = (uint16_t)ms;
    app_car_state_unlock();
    app_uart_stm32_send_fmt("TEL,%d\r\n", ms);
}

static void sys_action_cb(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == 0)
    {
        app_uart_stm32_send_fmt("PING\r\n");
    }
    else
    {
        confirm_action(1);
    }
}

/* ----------------- Wi-Fi 热点自定义子页回调（5列超大按键分页键盘） ----------------- */
static const char * const s_kb_map_num[] = {
    "1", "2", "3", "4", "5", "\n",
    "6", "7", "8", "9", "0", "\n",
    "_", "-", ".", "@", LV_SYMBOL_BACKSPACE, "\n",
    "a-m", "n-z", "默认", "完成", ""
};
static const char * const s_kb_map_lc1[] = {
    "a", "b", "c", "d", "e", "\n",
    "f", "g", "h", "i", "j", "\n",
    "k", "l", "m", "_", LV_SYMBOL_BACKSPACE, "\n",
    "123", "n-z", "大写", "完成", ""
};
static const char * const s_kb_map_lc2[] = {
    "n", "o", "p", "q", "r", "\n",
    "s", "t", "u", "v", "w", "\n",
    "x", "y", "z", "-", LV_SYMBOL_BACKSPACE, "\n",
    "123", "a-m", "大写", "完成", ""
};
static const char * const s_kb_map_uc1[] = {
    "A", "B", "C", "D", "E", "\n",
    "F", "G", "H", "I", "J", "\n",
    "K", "L", "M", "_", LV_SYMBOL_BACKSPACE, "\n",
    "123", "N-Z", "小写", "完成", ""
};
static const char * const s_kb_map_uc2[] = {
    "N", "O", "P", "Q", "R", "\n",
    "S", "T", "U", "V", "W", "\n",
    "X", "Y", "Z", "-", LV_SYMBOL_BACKSPACE, "\n",
    "123", "A-M", "小写", "完成", ""
};
static const char * const * const s_kb_maps[5] = {
    s_kb_map_num, s_kb_map_lc1, s_kb_map_lc2, s_kb_map_uc1, s_kb_map_uc2
};

static void wifi_set_kb_mode(uint8_t mode)
{
    if (mode >= 5 || s_wifi_kb_mtx == NULL) return;
    s_wifi_kb_mode = mode;
    lv_buttonmatrix_set_map(s_wifi_kb_mtx, s_kb_maps[mode]);
}

static void wifi_stash_current_field(void)
{
    if (s_wifi_ta == NULL) return;
    const char *txt = lv_textarea_get_text(s_wifi_ta);
    if (s_wifi_field == 0)
    {
        strncpy(s_wifi_edit_ssid, txt, sizeof(s_wifi_edit_ssid) - 1);
        s_wifi_edit_ssid[sizeof(s_wifi_edit_ssid) - 1] = '\0';
    }
    else
    {
        strncpy(s_wifi_edit_pass, txt, sizeof(s_wifi_edit_pass) - 1);
        s_wifi_edit_pass[sizeof(s_wifi_edit_pass) - 1] = '\0';
    }
}

static void wifi_select_field(uint8_t field, bool stash_prev)
{
    if (s_wifi_ta == NULL) return;
    if (stash_prev)
    {
        wifi_stash_current_field();
    }
    s_wifi_field = (field != 0) ? 1 : 0;

    for (uint8_t i = 0; i < 2; i++)
    {
        bool act = (i == s_wifi_field);
        lv_obj_set_style_bg_color(s_wifi_tab_btns[i], act ? C_BLUE : C_MINT_SOFT, 0);
        lv_obj_set_style_text_color(s_wifi_tab_lbls[i], act ? lv_color_white() : C_TEXT, 0);
    }

    if (s_wifi_field == 0)
    {
        lv_textarea_set_max_length(s_wifi_ta, CAR_WIFI_SSID_MAX_LEN);
        lv_textarea_set_placeholder_text(s_wifi_ta, "热点名: 1-24位英文数字");
        lv_textarea_set_text(s_wifi_ta, s_wifi_edit_ssid);
    }
    else
    {
        lv_textarea_set_max_length(s_wifi_ta, CAR_WIFI_PASS_MAX_LEN);
        lv_textarea_set_placeholder_text(s_wifi_ta, "密码: 留空或8-24位");
        lv_textarea_set_text(s_wifi_ta, s_wifi_edit_pass);
    }
    lv_obj_add_state(s_wifi_ta, LV_STATE_FOCUSED);
    /* 默认打开大数字键，方便直接给 Reach_Car 加编号或输数字密码 */
    wifi_set_kb_mode(0);
}

static void set_wifi_page_visible(bool visible)
{
    if (s_wifi_page == NULL) return;
    if (visible)
    {
        car_state_t st;
        app_car_state_snapshot(&st);
        strncpy(s_wifi_edit_ssid, st.wifi_ssid, sizeof(s_wifi_edit_ssid) - 1);
        s_wifi_edit_ssid[sizeof(s_wifi_edit_ssid) - 1] = '\0';
        strncpy(s_wifi_edit_pass, st.wifi_pass, sizeof(s_wifi_edit_pass) - 1);
        s_wifi_edit_pass[sizeof(s_wifi_edit_pass) - 1] = '\0';
        wifi_select_field(0, false);
        lv_obj_remove_flag(s_wifi_page, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_wifi_page);
    }
    else
    {
        lv_obj_add_flag(s_wifi_page, LV_OBJ_FLAG_HIDDEN);
    }
    s_cache_valid = false;
}

static void sys_open_wifi_cb(lv_event_t *e)
{
    (void)e;
    set_wifi_page_visible(true);
}

static void wifi_tab_cb(lv_event_t *e)
{
    uint8_t field = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    wifi_select_field(field, true);
}

static void wifi_save_and_close(void)
{
    wifi_stash_current_field();

    car_state_t st;
    app_car_state_snapshot(&st);
    if (st.stm32_online && st.mode != 0)
    {
        show_toast("请先停车再修改热点");
        return;
    }

    /* 等待在途 SPI LCD DMA 完成再写 NVS Flash，避免关 Cache 期间触发 SPI 完成回调 */
    bsp_display_wait_flush_done();

    char err[48] = {0};
    if (!app_web_server_set_ap_config(s_wifi_edit_ssid, s_wifi_edit_pass, err, sizeof(err)))
    {
        show_toast(err[0] ? err : "热点设置无效");
        return;
    }

    set_wifi_page_visible(false);
    show_toast("热点已更新并掉电保存");
}

static void wifi_btn_cb(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == 0)
    {
        set_wifi_page_visible(false);
    }
    else if (act == 1)
    {
        wifi_save_and_close();
    }
    else if (act == 2)
    {
        lv_textarea_set_text(s_wifi_ta, "");
    }
}

static void wifi_kb_mtx_cb(lv_event_t *e)
{
    lv_obj_t *mtx = lv_event_get_target(e);
    uint32_t id = lv_buttonmatrix_get_selected_button(mtx);
    if (id == LV_BUTTONMATRIX_BUTTON_NONE) return;
    const char *txt = lv_buttonmatrix_get_button_text(mtx, id);
    if (txt == NULL) return;

    if (strcmp(txt, "123") == 0)      { wifi_set_kb_mode(0); return; }
    if (strcmp(txt, "a-m") == 0)      { wifi_set_kb_mode(1); return; }
    if (strcmp(txt, "n-z") == 0)      { wifi_set_kb_mode(2); return; }
    if (strcmp(txt, "A-M") == 0)      { wifi_set_kb_mode(3); return; }
    if (strcmp(txt, "N-Z") == 0)      { wifi_set_kb_mode(4); return; }
    if (strcmp(txt, "大写") == 0)     { wifi_set_kb_mode(s_wifi_kb_mode == 2 ? 4 : 3); return; }
    if (strcmp(txt, "小写") == 0)     { wifi_set_kb_mode(s_wifi_kb_mode == 4 ? 2 : 1); return; }
    if (strcmp(txt, "默认") == 0)
    {
        strncpy(s_wifi_edit_ssid, CAR_WIFI_AP_SSID, sizeof(s_wifi_edit_ssid) - 1);
        strncpy(s_wifi_edit_pass, CAR_WIFI_AP_PASS, sizeof(s_wifi_edit_pass) - 1);
        lv_textarea_set_text(s_wifi_ta, s_wifi_field == 0 ? s_wifi_edit_ssid : s_wifi_edit_pass);
        show_toast("已填默认热点，点保存生效");
        return;
    }
    if (strcmp(txt, "完成") == 0)
    {
        wifi_save_and_close();
        return;
    }
    if (strcmp(txt, LV_SYMBOL_BACKSPACE) == 0)
    {
        lv_textarea_delete_char(s_wifi_ta);
        return;
    }
    lv_textarea_add_text(s_wifi_ta, txt);
}

/* ----------------- 扫码连接二维码子页回调 ----------------- */
static size_t qr_escape_wifi_field(const char *src, char *dst, size_t dst_sz)
{
    size_t j = 0;
    for (size_t i = 0; src[i] != '\0' && j + 2 < dst_sz; i++)
    {
        char c = src[i];
        if (c == '\\' || c == ';' || c == ',' || c == ':' || c == '"')
        {
            dst[j++] = '\\';
        }
        dst[j++] = c;
    }
    dst[j] = '\0';
    return j;
}

static void qr_refresh_content(uint8_t mode)
{
    if (s_qr_obj == NULL || s_qr_info_lbl == NULL) return;
    s_qr_mode = (mode != 0) ? 1 : 0;

    lv_obj_set_style_bg_color(s_qr_tab_btns[0], (s_qr_mode == 0) ? C_MINT : C_MINT_SOFT, 0);
    lv_obj_set_style_text_color(s_qr_tab_lbls[0], (s_qr_mode == 0) ? lv_color_white() : C_TEXT, 0);
    lv_obj_set_style_bg_color(s_qr_tab_btns[1], (s_qr_mode == 1) ? C_BLUE : C_MINT_SOFT, 0);
    lv_obj_set_style_text_color(s_qr_tab_lbls[1], (s_qr_mode == 1) ? lv_color_white() : C_TEXT, 0);

    car_state_t st;
    app_car_state_snapshot(&st);
    const char *ssid = st.wifi_ssid[0] ? st.wifi_ssid : CAR_WIFI_AP_SSID;
    const char *pass = st.wifi_pass;

    if (s_qr_mode == 0)
    {
        char esc_s[64], esc_p[64], payload[160];
        qr_escape_wifi_field(ssid, esc_s, sizeof(esc_s));
        qr_escape_wifi_field(pass, esc_p, sizeof(esc_p));
        if (pass[0] == '\0')
        {
            snprintf(payload, sizeof(payload), "WIFI:T:nopass;S:%s;;", esc_s);
        }
        else
        {
            snprintf(payload, sizeof(payload), "WIFI:T:WPA;S:%s;P:%s;;", esc_s, esc_p);
        }
        (void)lv_qrcode_update(s_qr_obj, payload, (uint32_t)strlen(payload));

        char info[160];
        snprintf(info, sizeof(info), "名称:%s\n密码:%s\n手机相机扫码连网",
                 ssid, pass[0] ? pass : "无密码");
        lv_label_set_text(s_qr_info_lbl, info);
    }
    else
    {
        static const char *url = "http://192.168.4.1";
        (void)lv_qrcode_update(s_qr_obj, url, (uint32_t)strlen(url));
        lv_label_set_text(s_qr_info_lbl, "http://192.168.4.1\n连上热点后再扫码\n打开网页控制台");
    }
}

static void set_qr_page_visible(bool visible)
{
    if (s_qr_page == NULL) return;
    if (visible)
    {
        qr_refresh_content(0);
        lv_obj_remove_flag(s_qr_page, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_qr_page);
    }
    else
    {
        lv_obj_add_flag(s_qr_page, LV_OBJ_FLAG_HIDDEN);
    }
    s_cache_valid = false;
}

static void sys_open_qr_cb(lv_event_t *e)
{
    (void)e;
    set_qr_page_visible(true);
}

static void qr_back_cb(lv_event_t *e)
{
    (void)e;
    set_qr_page_visible(false);
}

static void qr_tab_cb(lv_event_t *e)
{
    uint8_t mode = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    qr_refresh_content(mode);
}

/* ----------------- 构建 4 个页面与顶/底栏 ----------------- */
static void build_top_bar(lv_obj_t *scr)
{
    lv_obj_t *bar = lv_obj_create(scr);
    lv_obj_set_pos(bar, 0, 0);
    lv_obj_set_size(bar, LCD_H_RES, 28);
    lv_obj_set_style_bg_color(bar, C_CARD, 0);
    lv_obj_set_style_border_color(bar, C_BORDER, 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_border_side(bar, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_radius(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_remove_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    /* 模式胶囊 */
    s_mode_pill = lv_obj_create(bar);
    lv_obj_set_pos(s_mode_pill, 6, 4);
    lv_obj_set_size(s_mode_pill, 52, 20);
    lv_obj_set_style_bg_color(s_mode_pill, C_MINT_SOFT, 0);
    lv_obj_set_style_border_width(s_mode_pill, 0, 0);
    lv_obj_set_style_radius(s_mode_pill, 10, 0);
    lv_obj_set_style_pad_all(s_mode_pill, 0, 0);
    lv_obj_remove_flag(s_mode_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_mode_lbl = lv_label_create(s_mode_pill);
    lv_label_set_text(s_mode_lbl, "待机");
    lv_obj_set_style_text_font(s_mode_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_mode_lbl, C_TEXT, 0);
    lv_obj_center(s_mode_lbl);

    /* STM32 链路绿点 */
    s_stm_dot = lv_obj_create(bar);
    lv_obj_set_pos(s_stm_dot, 66, 10);
    lv_obj_set_size(s_stm_dot, 8, 8);
    lv_obj_set_style_radius(s_stm_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_stm_dot, C_MUTED, 0);
    lv_obj_set_style_border_width(s_stm_dot, 0, 0);
    lv_obj_remove_flag(s_stm_dot, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *stm_txt = lv_label_create(bar);
    lv_label_set_text(stm_txt, "主控");
    lv_obj_set_pos(stm_txt, 77, 7);
    lv_obj_set_style_text_font(stm_txt, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(stm_txt, C_MUTED, 0);

    /* 蓝牙状态图标 */
    s_ble_lbl = lv_label_create(bar);
    lv_label_set_text(s_ble_lbl, LV_SYMBOL_BLUETOOTH " 蓝牙");
    lv_obj_set_pos(s_ble_lbl, 114, 7);
    lv_obj_set_style_text_font(s_ble_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_ble_lbl, C_MUTED, 0);

    /* 右上角电池文字 + 矢量小电池图标 */
    s_bat_txt = lv_label_create(bar);
    lv_label_set_text(s_bat_txt, "--.-V --%");
    lv_obj_set_pos(s_bat_txt, 200, 7);
    lv_obj_set_size(s_bat_txt, 82, 16);
    lv_obj_set_style_text_align(s_bat_txt, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_bat_txt, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_bat_txt, C_TEXT, 0);

    s_bat_body = lv_obj_create(bar);
    lv_obj_set_pos(s_bat_body, 286, 7);
    lv_obj_set_size(s_bat_body, 24, 13);
    lv_obj_set_style_bg_color(s_bat_body, C_CARD, 0);
    lv_obj_set_style_border_color(s_bat_body, C_TEXT, 0);
    lv_obj_set_style_border_width(s_bat_body, 2, 0);
    lv_obj_set_style_radius(s_bat_body, 3, 0);
    lv_obj_set_style_pad_all(s_bat_body, 0, 0);
    lv_obj_remove_flag(s_bat_body, LV_OBJ_FLAG_SCROLLABLE);

    s_bat_fill = lv_obj_create(s_bat_body);
    lv_obj_set_pos(s_bat_fill, 2, 2);
    lv_obj_set_size(s_bat_fill, 0, 5);
    lv_obj_set_style_bg_color(s_bat_fill, C_MINT, 0);
    lv_obj_set_style_border_width(s_bat_fill, 0, 0);
    lv_obj_set_style_radius(s_bat_fill, 1, 0);
    lv_obj_remove_flag(s_bat_fill, LV_OBJ_FLAG_SCROLLABLE);

    s_bat_nub = lv_obj_create(bar);
    lv_obj_set_pos(s_bat_nub, 310, 10);
    lv_obj_set_size(s_bat_nub, 3, 7);
    lv_obj_set_style_bg_color(s_bat_nub, C_TEXT, 0);
    lv_obj_set_style_border_width(s_bat_nub, 0, 0);
    lv_obj_set_style_radius(s_bat_nub, 1, 0);
    lv_obj_remove_flag(s_bat_nub, LV_OBJ_FLAG_SCROLLABLE);
}

static void build_nav_bar(lv_obj_t *scr)
{
    lv_obj_t *nav = lv_obj_create(scr);
    lv_obj_set_pos(nav, 0, 204);
    lv_obj_set_size(nav, LCD_H_RES, 36);
    lv_obj_set_style_bg_color(nav, C_CARD, 0);
    lv_obj_set_style_border_color(nav, C_BORDER, 0);
    lv_obj_set_style_border_width(nav, 1, 0);
    lv_obj_set_style_border_side(nav, LV_BORDER_SIDE_TOP, 0);
    lv_obj_set_style_radius(nav, 0, 0);
    lv_obj_set_style_pad_all(nav, 0, 0);
    lv_obj_remove_flag(nav, LV_OBJ_FLAG_SCROLLABLE);

    static const char *labels[5] = { "仪表", "循迹", "舵机", "调参", "系统" };
    for (uint8_t i = 0; i < 5; i++)
    {
        s_nav_btns[i] = create_btn(nav,
                                   5 + i * 63,
                                   4,
                                   59,
                                   28,
                                   C_MINT_SOFT,
                                   C_TEXT,
                                   labels[i],
                                   &ui_font_cn_14,
                                   nav_btn_cb,
                                   (void *)(uintptr_t)i,
                                   &s_nav_lbls[i]);
    }
}

static void build_page_home(lv_obj_t *page)
{
    /* 左侧速度卡片（适度收紧高度，为下方大号计时与圈数卡片让出空间） */
    lv_obj_t *vel_card = create_card(page, 6, 6, 196, 94);

    lv_obj_t *title = lv_label_create(vel_card);
    lv_label_set_text(title, "轮速监测 (mm/s)");
    lv_obj_set_pos(title, 10, 5);
    lv_obj_set_style_text_font(title, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(title, C_MUTED, 0);

    s_home_vl_lbl = lv_label_create(vel_card);
    lv_label_set_text(s_home_vl_lbl, "左:    0");
    lv_obj_set_pos(s_home_vl_lbl, 10, 22);
    lv_obj_set_style_text_font(s_home_vl_lbl, &ui_font_cn_16, 0);
    lv_obj_set_style_text_color(s_home_vl_lbl, C_TEXT, 0);

    s_home_vl_bar = lv_bar_create(vel_card);
    lv_obj_set_pos(s_home_vl_bar, 96, 27);
    lv_obj_set_size(s_home_vl_bar, 90, 10);
    lv_bar_set_mode(s_home_vl_bar, LV_BAR_MODE_SYMMETRICAL);
    lv_bar_set_range(s_home_vl_bar, -1100, 1100);
    lv_obj_set_style_bg_color(s_home_vl_bar, C_TRACK_BG, 0);
    lv_obj_set_style_bg_color(s_home_vl_bar, C_MINT, LV_PART_INDICATOR);

    s_home_vr_lbl = lv_label_create(vel_card);
    lv_label_set_text(s_home_vr_lbl, "右:    0");
    lv_obj_set_pos(s_home_vr_lbl, 10, 48);
    lv_obj_set_style_text_font(s_home_vr_lbl, &ui_font_cn_16, 0);
    lv_obj_set_style_text_color(s_home_vr_lbl, C_TEXT, 0);

    s_home_vr_bar = lv_bar_create(vel_card);
    lv_obj_set_pos(s_home_vr_bar, 96, 53);
    lv_obj_set_size(s_home_vr_bar, 90, 10);
    lv_bar_set_mode(s_home_vr_bar, LV_BAR_MODE_SYMMETRICAL);
    lv_bar_set_range(s_home_vr_bar, -1100, 1100);
    lv_obj_set_style_bg_color(s_home_vr_bar, C_TRACK_BG, 0);
    lv_obj_set_style_bg_color(s_home_vr_bar, C_BLUE, LV_PART_INDICATOR);

    s_home_tgt_lbl = lv_label_create(vel_card);
    lv_label_set_text(s_home_tgt_lbl, "目标 左:0   右:0");
    lv_obj_set_pos(s_home_tgt_lbl, 10, 74);
    lv_obj_set_style_text_font(s_home_tgt_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_home_tgt_lbl, C_MUTED, 0);

    /* 左下大号计时 / 圈数 / 偏差卡片 */
    lv_obj_t *err_card = create_card(page, 6, 104, 196, 66);

    s_home_time_lbl = lv_label_create(err_card);
    lv_label_set_text(s_home_time_lbl, "0.00s");
    lv_obj_set_pos(s_home_time_lbl, 8, 3);
    lv_obj_set_style_text_font(s_home_time_lbl, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(s_home_time_lbl, C_MINT_DARK, 0);

    s_home_lap_lbl = lv_label_create(err_card);
    lv_label_set_text(s_home_lap_lbl, "圈 0/1");
    lv_obj_set_pos(s_home_lap_lbl, 112, 7);
    lv_obj_set_size(s_home_lap_lbl, 76, 20);
    lv_obj_set_style_text_align(s_home_lap_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_home_lap_lbl, &ui_font_cn_16, 0);
    lv_obj_set_style_text_color(s_home_lap_lbl, C_TEXT, 0);

    s_home_err_lbl = lv_label_create(err_card);
    lv_label_set_text(s_home_err_lbl, "就绪");
    lv_obj_set_pos(s_home_err_lbl, 8, 31);
    lv_obj_set_width(s_home_err_lbl, 180);
    lv_label_set_long_mode(s_home_err_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_home_err_lbl, &ui_font_cn_14, 0);
    lv_obj_set_style_text_color(s_home_err_lbl, C_TEXT, 0);

    s_home_err_bar = lv_bar_create(err_card);
    lv_obj_set_pos(s_home_err_bar, 8, 52);
    lv_obj_set_size(s_home_err_bar, 180, 8);
    lv_bar_set_mode(s_home_err_bar, LV_BAR_MODE_SYMMETRICAL);
    lv_bar_set_range(s_home_err_bar, -100, 100);
    lv_obj_set_style_bg_color(s_home_err_bar, C_TRACK_BG, 0);
    lv_obj_set_style_bg_color(s_home_err_bar, C_MINT, LV_PART_INDICATOR);

    /* 右侧快捷大按钮：状态自适应巡线启停 + 待机滑行/解除急停 + 大急停 */
    s_home_track_btn = create_btn(page, 208, 6, 106, 48, C_MINT, lv_color_white(),
                                  LV_SYMBOL_PLAY " 自动巡线", &ui_font_cn_16,
                                  home_mode_cb, (void *)(intptr_t)2, &s_home_track_lbl);

    s_home_aux_btn = create_btn(page, 208, 60, 106, 42, C_MINT_SOFT, C_TEXT,
                                "待机滑行", &ui_font_cn_14,
                                home_mode_cb, (void *)(intptr_t)-2, &s_home_aux_lbl);

    create_btn(page, 208, 108, 106, 62, C_RED, lv_color_white(),
               LV_SYMBOL_STOP " 急停", &ui_font_cn_16,
               home_mode_cb, (void *)(intptr_t)-1, NULL);
}

static void build_page_track(lv_obj_t *page)
{
    /* 上部 8 路实时柱状图卡片 */
    lv_obj_t *graph = create_card(page, 6, 4, 308, 94);

    lv_obj_t *t = lv_label_create(graph);
    lv_label_set_text(t, "8路红外循迹");
    lv_obj_set_pos(t, 8, 4);
    lv_obj_set_style_text_font(t, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(t, C_MUTED, 0);

    s_trk_info_lbl = lv_label_create(graph);
    lv_label_set_text(s_trk_info_lbl, "掩码:00 偏:0");
    lv_obj_set_pos(s_trk_info_lbl, 150, 4);
    lv_obj_set_size(s_trk_info_lbl, 150, 14);
    lv_obj_set_style_text_align(s_trk_info_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_trk_info_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_trk_info_lbl, C_TEXT, 0);

    for (int i = 0; i < 8; i++)
    {
        int32_t x = 14 + i * 36;
        s_trk_bars[i] = lv_bar_create(graph);
        lv_obj_set_pos(s_trk_bars[i], x, 20);
        lv_obj_set_size(s_trk_bars[i], 24, 52);
        lv_bar_set_range(s_trk_bars[i], 0, 255);
        lv_obj_set_style_bg_color(s_trk_bars[i], C_TRACK_BG, 0);
        lv_obj_set_style_bg_color(s_trk_bars[i], C_MINT, LV_PART_INDICATOR);
        lv_obj_set_style_radius(s_trk_bars[i], 4, 0);
        lv_obj_set_style_radius(s_trk_bars[i], 4, LV_PART_INDICATOR);

        s_trk_dots[i] = lv_obj_create(graph);
        lv_obj_set_pos(s_trk_dots[i], x + 6, 77);
        lv_obj_set_size(s_trk_dots[i], 12, 12);
        lv_obj_set_style_radius(s_trk_dots[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(s_trk_dots[i], C_TRACK_BG, 0);
        lv_obj_set_style_border_color(s_trk_dots[i], C_BORDER, 0);
        lv_obj_set_style_border_width(s_trk_dots[i], 1, 0);
        lv_obj_remove_flag(s_trk_dots[i], LV_OBJ_FLAG_SCROLLABLE);
    }

    /* 红色阈值参考横线 */
    s_trk_th_line = lv_obj_create(graph);
    lv_obj_set_pos(s_trk_th_line, 10, 52);
    lv_obj_set_size(s_trk_th_line, 288, 2);
    lv_obj_set_style_bg_color(s_trk_th_line, C_RED, 0);
    lv_obj_set_style_border_width(s_trk_th_line, 0, 0);
    lv_obj_remove_flag(s_trk_th_line, LV_OBJ_FLAG_SCROLLABLE);

    /* 下部阈值微调与红外校准入口（放大触控热区至 28px 高） */
    lv_obj_t *ctrl = create_card(page, 6, 102, 308, 70);

    lv_obj_t *th_lbl = lv_label_create(ctrl);
    lv_label_set_text(th_lbl, "阈值");
    lv_obj_set_pos(th_lbl, 8, 12);
    lv_obj_set_style_text_font(th_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(th_lbl, C_MUTED, 0);

    create_btn(ctrl, 38, 5, 32, 28, C_MINT_SOFT, C_TEXT, "-", &lv_font_montserrat_16,
               trk_th_step_cb, (void *)(intptr_t)-5, NULL);

    s_trk_th_slider = lv_slider_create(ctrl);
    lv_obj_set_pos(s_trk_th_slider, 78, 14);
    lv_obj_set_size(s_trk_th_slider, 150, 10);
    lv_slider_set_range(s_trk_th_slider, 0, 255);
    lv_slider_set_value(s_trk_th_slider, 100, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_trk_th_slider, C_TRACK_BG, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_trk_th_slider, C_MINT, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_trk_th_slider, C_MINT_DARK, LV_PART_KNOB);
    lv_obj_add_event_cb(s_trk_th_slider, trk_th_slider_cb, LV_EVENT_ALL, NULL);

    create_btn(ctrl, 234, 5, 32, 28, C_MINT_SOFT, C_TEXT, "+", &lv_font_montserrat_16,
               trk_th_step_cb, (void *)(intptr_t)5, NULL);

    s_trk_th_val_lbl = lv_label_create(ctrl);
    lv_label_set_text(s_trk_th_val_lbl, "100");
    lv_obj_set_pos(s_trk_th_val_lbl, 268, 11);
    lv_obj_set_size(s_trk_th_val_lbl, 34, 16);
    lv_obj_set_style_text_align(s_trk_th_val_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_trk_th_val_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_trk_th_val_lbl, C_TEXT, 0);

    s_trk_pol_btn = create_btn(ctrl, 8, 37, 118, 28, C_MINT_SOFT, C_TEXT,
                               "极性:黑低", &ui_font_cn_12,
                               trk_pol_cb, NULL, &s_trk_pol_lbl);

    create_btn(ctrl, 134, 37, 166, 28, C_MINT, lv_color_white(),
               "红外校准 " LV_SYMBOL_RIGHT, &ui_font_cn_12,
               trk_open_cal_cb, NULL, NULL);
}

static void build_page_ir_cal(lv_obj_t *page)
{
    /* 顶部子页导航栏：返回 + 标题 + 白底/黑底已记录数值 */
    create_btn(page, 6, 3, 58, 26, C_MINT_SOFT, C_TEXT,
               LV_SYMBOL_LEFT " 返回", &ui_font_cn_12,
               cal_back_cb, NULL, NULL);

    lv_obj_t *title = lv_label_create(page);
    lv_label_set_text(title, "红外校准");
    lv_obj_set_pos(title, 69, 7);
    lv_obj_set_style_text_font(title, &ui_font_cn_14, 0);
    lv_obj_set_style_text_color(title, C_TEXT, 0);

    s_cal_status_lbl = lv_label_create(page);
    lv_label_set_text(s_cal_status_lbl, "白:--  黑:--");
    lv_obj_set_pos(s_cal_status_lbl, 134, 8);
    lv_obj_set_size(s_cal_status_lbl, 180, 16);
    lv_obj_set_style_text_align(s_cal_status_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_cal_status_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_cal_status_lbl, C_MUTED, 0);

    /* 中部 8 路双排监测卡片（净值柱/数字 + 各路环境底噪均值） */
    lv_obj_t *card = create_card(page, 6, 33, 308, 96);

    lv_obj_t *sub = lv_label_create(card);
    lv_label_set_text(sub, "各路净值 / 环境底噪");
    lv_obj_set_pos(sub, 8, 4);
    lv_obj_set_style_text_font(sub, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(sub, C_MUTED, 0);

    s_cal_th_lbl = lv_label_create(card);
    lv_label_set_text(s_cal_th_lbl, "阈值:100");
    lv_obj_set_pos(s_cal_th_lbl, 210, 4);
    lv_obj_set_size(s_cal_th_lbl, 90, 14);
    lv_obj_set_style_text_align(s_cal_th_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_cal_th_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_cal_th_lbl, C_MINT_DARK, 0);

    for (int i = 0; i < 8; i++)
    {
        int32_t col_x = 6 + i * 37;
        s_cal_bars[i] = lv_bar_create(card);
        lv_obj_set_pos(s_cal_bars[i], col_x + 8, 21);
        lv_obj_set_size(s_cal_bars[i], 20, 40);
        lv_bar_set_range(s_cal_bars[i], 0, 255);
        lv_obj_set_style_bg_color(s_cal_bars[i], C_TRACK_BG, 0);
        lv_obj_set_style_bg_color(s_cal_bars[i], C_MINT, LV_PART_INDICATOR);
        lv_obj_set_style_radius(s_cal_bars[i], 3, 0);
        lv_obj_set_style_radius(s_cal_bars[i], 3, LV_PART_INDICATOR);

        s_cal_raw_lbls[i] = lv_label_create(card);
        lv_label_set_text(s_cal_raw_lbls[i], "0");
        lv_obj_set_pos(s_cal_raw_lbls[i], col_x, 63);
        lv_obj_set_size(s_cal_raw_lbls[i], 36, 13);
        lv_obj_set_style_text_align(s_cal_raw_lbls[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(s_cal_raw_lbls[i], &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(s_cal_raw_lbls[i], C_TEXT, 0);

        s_cal_env_lbls[i] = lv_label_create(card);
        lv_label_set_text(s_cal_env_lbls[i], "底0");
        lv_obj_set_pos(s_cal_env_lbls[i], col_x, 77);
        lv_obj_set_size(s_cal_env_lbls[i], 36, 13);
        lv_obj_set_style_text_align(s_cal_env_lbls[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(s_cal_env_lbls[i], &ui_font_cn_12, 0);
        lv_obj_set_style_text_color(s_cal_env_lbls[i], C_MUTED, 0);
    }

    /* 底部 4 个大按钮：1环境 -> 2白底 -> 3黑底 -> 4保存 */
    create_btn(page, 6, 135, 72, 35, C_BLUE, lv_color_white(),
               "1环境", &ui_font_cn_14,
               cal_action_cb, (void *)(intptr_t)0, NULL);

    lv_obj_t *wbtn = create_btn(page, 83, 135, 74, 35, C_CARD, C_TEXT,
                                "2白底", &ui_font_cn_14,
                                cal_action_cb, (void *)(intptr_t)1, NULL);
    lv_obj_set_style_border_color(wbtn, C_BORDER, 0);
    lv_obj_set_style_border_width(wbtn, 1, 0);

    create_btn(page, 162, 135, 74, 35, C_TEXT, lv_color_white(),
               "3黑底", &ui_font_cn_14,
               cal_action_cb, (void *)(intptr_t)2, NULL);

    create_btn(page, 241, 135, 73, 35, C_MINT, lv_color_white(),
               "4保存", &ui_font_cn_14,
               cal_action_cb, (void *)(intptr_t)3, NULL);
}

static void build_page_servo(lv_obj_t *page)
{
    /* 上卡片：实时脉宽微调滑条 + 精细 -10 / +10 us 步进 */
    lv_obj_t *top = create_card(page, 6, 4, 308, 64);

    lv_obj_t *t = lv_label_create(top);
    lv_label_set_text(t, "舵机限位校准 (PB1)");
    lv_obj_set_pos(t, 8, 5);
    lv_obj_set_style_text_font(t, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(t, C_MUTED, 0);

    s_srv_cur_lbl = lv_label_create(top);
    lv_label_set_text(s_srv_cur_lbl, "1500us (0%)");
    lv_obj_set_pos(s_srv_cur_lbl, 150, 4);
    lv_obj_set_size(s_srv_cur_lbl, 150, 16);
    lv_obj_set_style_text_align(s_srv_cur_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_srv_cur_lbl, &ui_font_cn_14, 0);
    lv_obj_set_style_text_color(s_srv_cur_lbl, C_MINT_DARK, 0);

    create_btn(top, 6, 28, 38, 28, C_MINT_SOFT, C_TEXT,
               LV_SYMBOL_LEFT, &lv_font_montserrat_14,
               srv_step_cb, (void *)(intptr_t)-10, NULL);

    s_srv_slider = lv_slider_create(top);
    lv_obj_set_pos(s_srv_slider, 52, 37);
    lv_obj_set_size(s_srv_slider, 204, 10);
    lv_slider_set_range(s_srv_slider, 0, 2000);
    lv_slider_set_value(s_srv_slider, 1000, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_srv_slider, C_TRACK_BG, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_srv_slider, C_MINT, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_srv_slider, C_MINT_DARK, LV_PART_KNOB);
    lv_obj_add_event_cb(s_srv_slider, srv_slider_cb, LV_EVENT_ALL, NULL);

    create_btn(top, 264, 28, 38, 28, C_MINT_SOFT, C_TEXT,
               LV_SYMBOL_RIGHT, &lv_font_montserrat_14,
               srv_step_cb, (void *)(intptr_t)10, NULL);

    /* 中卡片：左限位 / 中位 / 右限位 三点标定记录 */
    lv_obj_t *mid = create_card(page, 6, 72, 308, 60);

    s_srv_l_lbl = lv_label_create(mid);
    lv_label_set_text(s_srv_l_lbl, "左限:1900");
    lv_obj_set_pos(s_srv_l_lbl, 6, 5);
    lv_obj_set_size(s_srv_l_lbl, 96, 15);
    lv_obj_set_style_text_align(s_srv_l_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_srv_l_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_srv_l_lbl, C_MUTED, 0);

    s_srv_c_lbl = lv_label_create(mid);
    lv_label_set_text(s_srv_c_lbl, "中位:1500");
    lv_obj_set_pos(s_srv_c_lbl, 106, 5);
    lv_obj_set_size(s_srv_c_lbl, 96, 15);
    lv_obj_set_style_text_align(s_srv_c_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_srv_c_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_srv_c_lbl, C_MINT_DARK, 0);

    s_srv_r_lbl = lv_label_create(mid);
    lv_label_set_text(s_srv_r_lbl, "右限:1100");
    lv_obj_set_pos(s_srv_r_lbl, 206, 5);
    lv_obj_set_size(s_srv_r_lbl, 96, 15);
    lv_obj_set_style_text_align(s_srv_r_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_srv_r_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_srv_r_lbl, C_MUTED, 0);

    create_btn(mid, 6, 26, 96, 28, C_BLUE_SOFT, C_BLUE,
               "设左限位", &ui_font_cn_12,
               srv_cal_cb, (void *)(intptr_t)'L', NULL);

    create_btn(mid, 106, 26, 96, 28, C_MINT_SOFT, C_MINT_DARK,
               "设为中位", &ui_font_cn_12,
               srv_cal_cb, (void *)(intptr_t)'C', NULL);

    create_btn(mid, 206, 26, 96, 28, C_BLUE_SOFT, C_BLUE,
               "设右限位", &ui_font_cn_12,
               srv_cal_cb, (void *)(intptr_t)'R', NULL);

    /* 底部 4 个快捷验证与掉电保存按钮 */
    create_btn(page, 6, 137, 72, 33, C_MINT_SOFT, C_TEXT,
               "测左限", &ui_font_cn_14,
               srv_test_cb, (void *)(intptr_t)-100, NULL);

    create_btn(page, 83, 137, 72, 33, C_MINT_SOFT, C_TEXT,
               "回中位", &ui_font_cn_14,
               srv_test_cb, (void *)(intptr_t)0, NULL);

    create_btn(page, 160, 137, 72, 33, C_MINT_SOFT, C_TEXT,
               "测右限", &ui_font_cn_14,
               srv_test_cb, (void *)(intptr_t)100, NULL);

    create_btn(page, 237, 137, 77, 33, C_MINT, lv_color_white(),
               "保存", &ui_font_cn_14,
               srv_test_cb, (void *)(intptr_t)999, NULL);
}

static void build_page_tune(lv_obj_t *page)
{
    static const char *tabs[4] = { "速度", "左PID", "右PID", "转向" };
    for (uint8_t i = 0; i < 4; i++)
    {
        s_tune_tab_btns[i] = create_btn(page,
                                        6 + i * 78,
                                        3,
                                        74,
                                        26,
                                        (i == 0) ? C_MINT : C_MINT_SOFT,
                                        (i == 0) ? lv_color_white() : C_TEXT,
                                        tabs[i],
                                        &ui_font_cn_12,
                                        tune_tab_cb,
                                        (void *)(uintptr_t)i,
                                        &s_tune_tab_lbls[i]);
    }

    lv_obj_t *card = create_card(page, 6, 33, 308, 103);
    for (int i = 0; i < 3; i++)
    {
        int32_t y = 6 + i * 32;
        s_tune_row_name[i] = lv_label_create(card);
        lv_label_set_text(s_tune_row_name[i], "参数");
        lv_obj_set_pos(s_tune_row_name[i], 10, y + 5);
        lv_obj_set_style_text_font(s_tune_row_name[i], &ui_font_cn_14, 0);
        lv_obj_set_style_text_color(s_tune_row_name[i], C_TEXT, 0);

        s_tune_row_minus[i] = create_btn(card, 126, y, 42, 26, C_MINT_SOFT, C_TEXT, "-", &lv_font_montserrat_20,
                                         tune_step_cb, (void *)(intptr_t)(i * 10 + 0), NULL);

        s_tune_row_val[i] = lv_label_create(card);
        lv_label_set_text(s_tune_row_val[i], "0.00");
        lv_obj_set_pos(s_tune_row_val[i], 172, y + 5);
        lv_obj_set_size(s_tune_row_val[i], 82, 18);
        lv_obj_set_style_text_align(s_tune_row_val[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(s_tune_row_val[i], &ui_font_cn_14, 0);
        lv_obj_set_style_text_color(s_tune_row_val[i], C_MINT_DARK, 0);

        s_tune_row_plus[i] = create_btn(card, 258, y, 42, 26, C_MINT_SOFT, C_TEXT, "+", &lv_font_montserrat_20,
                                        tune_step_cb, (void *)(intptr_t)(i * 10 + 1), NULL);
    }

    create_btn(page, 6, 141, 98, 29, C_MINT_SOFT, C_TEXT,
               LV_SYMBOL_REFRESH " 同步", &ui_font_cn_14,
               tune_action_cb, (void *)(intptr_t)0, NULL);

    s_tune_copy_btn = create_btn(page, 111, 141, 98, 29, C_BLUE_SOFT, C_BLUE,
                                 "左->右", &ui_font_cn_14,
                                 tune_action_cb, (void *)(intptr_t)1, NULL);
    lv_obj_add_flag(s_tune_copy_btn, LV_OBJ_FLAG_HIDDEN);

    create_btn(page, 216, 141, 98, 29, C_MINT, lv_color_white(),
               LV_SYMBOL_SAVE " 保存", &ui_font_cn_14,
               tune_action_cb, (void *)(intptr_t)2, NULL);
}

static void build_page_sys(lv_obj_t *page)
{
    lv_obj_t *ble_card = create_card(page, 6, 4, 308, 66);

    s_sys_ble_lbl = lv_label_create(ble_card);
    lv_label_set_text(s_sys_ble_lbl, LV_SYMBOL_WIFI " 热点:Reach_Car (0连)");
    lv_obj_set_pos(s_sys_ble_lbl, 10, 7);
    lv_obj_set_width(s_sys_ble_lbl, 166);
    lv_label_set_long_mode(s_sys_ble_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_sys_ble_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_sys_ble_lbl, C_TEXT, 0);

    s_sys_pkt_lbl = lv_label_create(ble_card);
    lv_label_set_text(s_sys_pkt_lbl, "密码:12345678  网页:0");
    lv_obj_set_pos(s_sys_pkt_lbl, 10, 26);
    lv_obj_set_width(s_sys_pkt_lbl, 166);
    lv_label_set_long_mode(s_sys_pkt_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_sys_pkt_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_sys_pkt_lbl, C_MUTED, 0);

    create_btn(ble_card, 180, 6, 58, 32, C_MINT, lv_color_white(),
               "扫码连", &ui_font_cn_12,
               sys_open_qr_cb, NULL, NULL);

    create_btn(ble_card, 242, 6, 58, 32, C_BLUE_SOFT, C_BLUE,
               "改热点", &ui_font_cn_12,
               sys_open_wifi_cb, NULL, NULL);

    s_sys_bat_lbl = lv_label_create(ble_card);
    lv_label_set_text(s_sys_bat_lbl, "3S电池: --.--V (--%)  蓝牙:广播");
    lv_obj_set_pos(s_sys_bat_lbl, 10, 46);
    lv_obj_set_style_text_font(s_sys_bat_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_sys_bat_lbl, C_MINT_DARK, 0);

    /* 背光与遥测频率卡片 */
    lv_obj_t *cfg_card = create_card(page, 6, 75, 308, 60);

    lv_obj_t *bl_t = lv_label_create(cfg_card);
    lv_label_set_text(bl_t, "亮度");
    lv_obj_set_pos(bl_t, 10, 9);
    lv_obj_set_style_text_font(bl_t, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(bl_t, C_MUTED, 0);

    lv_obj_t *bl_sl = lv_slider_create(cfg_card);
    lv_obj_set_pos(bl_sl, 56, 11);
    lv_obj_set_size(bl_sl, 196, 10);
    lv_slider_set_range(bl_sl, 15, 100);
    lv_slider_set_value(bl_sl, bsp_display_get_backlight(), LV_ANIM_OFF);
    lv_obj_set_style_bg_color(bl_sl, C_TRACK_BG, LV_PART_MAIN);
    lv_obj_set_style_bg_color(bl_sl, C_MINT, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(bl_sl, C_MINT_DARK, LV_PART_KNOB);
    lv_obj_add_event_cb(bl_sl, sys_bl_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_sys_bl_lbl = lv_label_create(cfg_card);
    lv_label_set_text(s_sys_bl_lbl, "85%");
    lv_obj_set_pos(s_sys_bl_lbl, 260, 8);
    lv_obj_set_style_text_font(s_sys_bl_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_sys_bl_lbl, C_TEXT, 0);

    lv_obj_t *tel_t = lv_label_create(cfg_card);
    lv_label_set_text(tel_t, "频率");
    lv_obj_set_pos(tel_t, 10, 36);
    lv_obj_set_style_text_font(tel_t, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(tel_t, C_MUTED, 0);

    static const int tel_vals[3] = { 50, 100, 200 };
    static const char *tel_strs[3] = { "50ms", "100ms", "200ms" };
    for (int i = 0; i < 3; i++)
    {
        s_sys_tel_btns[i] = create_btn(cfg_card, 56 + i * 82, 31, 74, 23,
                                       (i == 1) ? C_MINT : C_MINT_SOFT,
                                       (i == 1) ? lv_color_white() : C_TEXT,
                                       tel_strs[i], &lv_font_montserrat_12,
                                       sys_tel_cb, (void *)(intptr_t)tel_vals[i],
                                       &s_sys_tel_lbls[i]);
    }

    create_btn(page, 6, 140, 148, 30, C_MINT_SOFT, C_TEXT,
               "测试主控连接", &ui_font_cn_14,
               sys_action_cb, (void *)(intptr_t)0, NULL);

    create_btn(page, 166, 140, 148, 30, C_RED_SOFT, C_RED,
               "恢复控制参数", &ui_font_cn_14,
               sys_action_cb, (void *)(intptr_t)1, NULL);
}

static void build_page_wifi_cfg(lv_obj_t *page)
{
    /* 顶行：返回 + 改名称/改密码切换 + 保存生效 */
    create_btn(page, 4, 2, 54, 26, C_MINT_SOFT, C_TEXT,
               LV_SYMBOL_LEFT " 返回", &ui_font_cn_12,
               wifi_btn_cb, (void *)(intptr_t)0, NULL);

    s_wifi_tab_btns[0] = create_btn(page, 62, 2, 82, 26, C_BLUE, lv_color_white(),
                                    "改名称", &ui_font_cn_12,
                                    wifi_tab_cb, (void *)(uintptr_t)0, &s_wifi_tab_lbls[0]);

    s_wifi_tab_btns[1] = create_btn(page, 148, 2, 82, 26, C_MINT_SOFT, C_TEXT,
                                    "改密码", &ui_font_cn_12,
                                    wifi_tab_cb, (void *)(uintptr_t)1, &s_wifi_tab_lbls[1]);

    create_btn(page, 236, 2, 80, 26, C_MINT, lv_color_white(),
               "保存生效", &ui_font_cn_12,
               wifi_btn_cb, (void *)(intptr_t)1, NULL);

    /* 单行大输入框 + 一键清空 */
    s_wifi_ta = lv_textarea_create(page);
    lv_obj_set_pos(s_wifi_ta, 4, 32);
    lv_obj_set_size(s_wifi_ta, 256, 30);
    lv_textarea_set_one_line(s_wifi_ta, true);
    lv_textarea_set_max_length(s_wifi_ta, CAR_WIFI_SSID_MAX_LEN);
    lv_obj_set_style_text_font(s_wifi_ta, &ui_font_cn_14, 0);
    lv_obj_set_style_bg_color(s_wifi_ta, C_CARD, 0);
    lv_obj_set_style_border_color(s_wifi_ta, C_MINT, 0);
    lv_obj_set_style_border_width(s_wifi_ta, 2, 0);
    lv_obj_set_style_radius(s_wifi_ta, 6, 0);
    lv_obj_set_style_pad_hor(s_wifi_ta, 8, 0);
    lv_obj_set_style_pad_ver(s_wifi_ta, 5, 0);

    create_btn(page, 264, 32, 52, 30, C_RED_SOFT, C_RED,
               "清空", &ui_font_cn_12,
               wifi_btn_cb, (void *)(intptr_t)2, NULL);

    /* 5 列超大按键分页键盘（单键约 60x33 px，零误触） */
    s_wifi_kb_mtx = lv_buttonmatrix_create(page);
    lv_obj_set_pos(s_wifi_kb_mtx, 2, 66);
    lv_obj_set_size(s_wifi_kb_mtx, LCD_H_RES - 4, 144);
    lv_buttonmatrix_set_map(s_wifi_kb_mtx, s_kb_map_num);
    lv_obj_set_style_bg_color(s_wifi_kb_mtx, C_BG, 0);
    lv_obj_set_style_border_width(s_wifi_kb_mtx, 0, 0);
    lv_obj_set_style_pad_all(s_wifi_kb_mtx, 2, 0);
    lv_obj_set_style_pad_row(s_wifi_kb_mtx, 4, 0);
    lv_obj_set_style_pad_column(s_wifi_kb_mtx, 4, 0);
    lv_obj_set_style_bg_color(s_wifi_kb_mtx, C_CARD, LV_PART_ITEMS);
    lv_obj_set_style_bg_color(s_wifi_kb_mtx, C_MINT_SOFT, LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_obj_set_style_border_color(s_wifi_kb_mtx, C_BORDER, LV_PART_ITEMS);
    lv_obj_set_style_border_width(s_wifi_kb_mtx, 1, LV_PART_ITEMS);
    lv_obj_set_style_radius(s_wifi_kb_mtx, 6, LV_PART_ITEMS);
    lv_obj_set_style_text_color(s_wifi_kb_mtx, C_TEXT, LV_PART_ITEMS);
    lv_obj_set_style_text_font(s_wifi_kb_mtx, &ui_font_cn_16, LV_PART_ITEMS);
    lv_obj_add_event_cb(s_wifi_kb_mtx, wifi_kb_mtx_cb, LV_EVENT_VALUE_CHANGED, NULL);
}

static void build_page_qr(lv_obj_t *page)
{
    create_btn(page, 4, 2, 56, 26, C_MINT_SOFT, C_TEXT,
               LV_SYMBOL_LEFT " 返回", &ui_font_cn_12,
               qr_back_cb, NULL, NULL);

    lv_obj_t *title = lv_label_create(page);
    lv_label_set_text(title, "扫码连接小车");
    lv_obj_set_pos(title, 68, 7);
    lv_obj_set_style_text_font(title, &ui_font_cn_14, 0);
    lv_obj_set_style_text_color(title, C_TEXT, 0);

    /* 左侧纯白卡片包住二维码（四周留 12px 白边静区，手机秒扫） */
    lv_obj_t *qr_card = create_card(page, 8, 34, 172, 172);
    lv_obj_set_style_bg_color(qr_card, lv_color_white(), 0);
    lv_obj_set_style_radius(qr_card, 8, 0);

    s_qr_obj = lv_qrcode_create(qr_card);
    lv_qrcode_set_size(s_qr_obj, 148);
    lv_qrcode_set_dark_color(s_qr_obj, lv_color_black());
    lv_qrcode_set_light_color(s_qr_obj, lv_color_white());
    lv_obj_center(s_qr_obj);

    /* 右侧切换 1.扫连WiFi / 2.扫开网页 + 说明 */
    s_qr_tab_btns[0] = create_btn(page, 186, 34, 128, 36, C_MINT, lv_color_white(),
                                  "1. 扫连WiFi", &ui_font_cn_14,
                                  qr_tab_cb, (void *)(uintptr_t)0, &s_qr_tab_lbls[0]);

    s_qr_tab_btns[1] = create_btn(page, 186, 76, 128, 36, C_MINT_SOFT, C_TEXT,
                                  "2. 扫开网页", &ui_font_cn_14,
                                  qr_tab_cb, (void *)(uintptr_t)1, &s_qr_tab_lbls[1]);

    lv_obj_t *info_card = create_card(page, 186, 118, 128, 88);
    s_qr_info_lbl = lv_label_create(info_card);
    lv_label_set_text(s_qr_info_lbl, "");
    lv_obj_set_pos(s_qr_info_lbl, 6, 6);
    lv_obj_set_width(s_qr_info_lbl, 116);
    lv_label_set_long_mode(s_qr_info_lbl, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_qr_info_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_qr_info_lbl, C_TEXT, 0);
}

/* ----------------- 50ms 脏检查数据刷新 ----------------- */
static void ui_refresh_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    car_state_t st;
    app_car_state_snapshot(&st);
    s_blink_tick++;

    /* 0. 环境校准超时保护（3 秒未收到 STM32 应答自动复位，防止永久卡在「采环境中...」） */
    if (st.env_cal_active && st.env_cal_start_us > 0 &&
        (esp_timer_get_time() - st.env_cal_start_us) >= 3000000LL)
    {
        app_car_state_lock();
        app_car_state_mut_locked()->env_cal_active = false;
        app_car_state_unlock();
        st.env_cal_active = false;
        show_toast("校准未完成");
    }

    /* 1. Toast 提示管理 */
    if (st.toast_seq != s_last_toast_seq)
    {
        s_last_toast_seq = st.toast_seq;
        show_toast(st.toast_msg);
    }
    if (!lv_obj_has_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN) &&
        esp_timer_get_time() >= s_toast_hide_us)
    {
        lv_obj_add_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
    }

    /* 2. 顶部状态栏（含右上角小电池图标 + 低压红闪） */
    if (!s_cache_valid || st.mode != s_ui_cache.mode || st.estop_locked != s_ui_cache.estop_locked || st.stm32_online != s_ui_cache.stm32_online)
    {
        static const char *mode_names[] = { "待机", "遥控", "巡线", "刹车" };
        uint8_t m = (st.mode <= 3) ? st.mode : 0;
        lv_label_set_text(s_mode_lbl, !st.stm32_online ? "离线" : st.estop_locked ? "已锁定" : mode_names[m]);
        lv_color_t bg = !st.stm32_online ? C_MUTED :
                        st.estop_locked  ? C_RED :
                        (m == 2) ? C_MINT : (m == 1) ? C_BLUE : (m == 3) ? C_RED : C_MINT_SOFT;
        lv_color_t fg = (!st.stm32_online || st.estop_locked || m != 0) ? lv_color_white() : C_TEXT;
        lv_obj_set_style_bg_color(s_mode_pill, bg, 0);
        lv_obj_set_style_text_color(s_mode_lbl, fg, 0);
    }

    if (!s_cache_valid || st.stm32_online != s_ui_cache.stm32_online)
    {
        lv_obj_set_style_bg_color(s_stm_dot, st.stm32_online ? C_MINT : C_MUTED, 0);
    }

    if (!s_cache_valid || st.ble_connected != s_ui_cache.ble_connected || st.ws_clients != s_ui_cache.ws_clients)
    {
        if (st.ws_clients > 0)
        {
            lv_label_set_text(s_ble_lbl, LV_SYMBOL_WIFI " 网页");
            lv_obj_set_style_text_color(s_ble_lbl, C_MINT, 0);
        }
        else if (st.ble_connected)
        {
            lv_label_set_text(s_ble_lbl, LV_SYMBOL_BLUETOOTH " 蓝牙");
            lv_obj_set_style_text_color(s_ble_lbl, C_BLUE, 0);
        }
        else
        {
            lv_label_set_text(s_ble_lbl, LV_SYMBOL_WIFI " 无线");
            lv_obj_set_style_text_color(s_ble_lbl, C_MUTED, 0);
        }
    }

    bool bat_changed = !s_cache_valid ||
                       st.bat_mv != s_ui_cache.bat_mv ||
                       st.bat_pct != s_ui_cache.bat_pct ||
                       st.bat_low != s_ui_cache.bat_low ||
                       (st.bat_low && ((s_blink_tick % 5) == 0));
    if (bat_changed)
    {
        char bbuf[20];
        if (st.bat_mv > 0)
        {
            snprintf(bbuf, sizeof(bbuf), "%u.%uV %u%%",
                     (unsigned)(st.bat_mv / 1000U),
                     (unsigned)((st.bat_mv % 1000U) / 100U),
                     (unsigned)st.bat_pct);
        }
        else
        {
            snprintf(bbuf, sizeof(bbuf), "--.-V --%%");
        }
        lv_label_set_text(s_bat_txt, bbuf);

        int32_t fill_w = ((int32_t)st.bat_pct * 16) / 100;
        if (st.bat_pct > 0 && fill_w < 2) fill_w = 2;
        lv_obj_set_width(s_bat_fill, fill_w);

        bool blink_red = st.bat_low && (((s_blink_tick / 5) & 1) == 0);
        lv_color_t frame_col = blink_red ? C_RED : C_TEXT;
        lv_color_t fill_col  = (st.bat_low || st.bat_pct <= 15) ? C_RED :
                               (st.bat_pct <= 35) ? C_AMBER : C_MINT;
        lv_obj_set_style_border_color(s_bat_body, frame_col, 0);
        lv_obj_set_style_bg_color(s_bat_nub, frame_col, 0);
        lv_obj_set_style_bg_color(s_bat_fill, fill_col, 0);
        lv_obj_set_style_text_color(s_bat_txt, blink_red ? C_RED : C_TEXT, 0);
    }

    if (s_active_page == 0 && (!s_cache_valid || st.stop_reason != s_ui_cache.stop_reason ||
        st.stm32_online != s_ui_cache.stm32_online || st.mode != s_ui_cache.mode ||
        st.estop_locked != s_ui_cache.estop_locked || st.safety_known != s_ui_cache.safety_known ||
        st.cal_state != s_ui_cache.cal_state ||
        st.track_lap_done != s_ui_cache.track_lap_done || st.track_laps != s_ui_cache.track_laps ||
        st.track_run_ms != s_ui_cache.track_run_ms || st.track_last_lap_ms != s_ui_cache.track_last_lap_ms))
    {
        /* 更新大号计时 (24px) 与圈数 (16px) */
        {
            char tbuf[20];
            snprintf(tbuf, sizeof(tbuf), "%lu.%02lus",
                     (unsigned long)(st.track_run_ms / 1000U),
                     (unsigned long)((st.track_run_ms % 1000U) / 10U));
            lv_label_set_text(s_home_time_lbl, tbuf);
            lv_obj_set_style_text_color(s_home_time_lbl,
                                        (st.mode == 2 || st.stop_reason == 6) ? C_MINT_DARK : C_TEXT, 0);

            char lbuf[20];
            if (st.track_laps > 0) snprintf(lbuf, sizeof(lbuf), "圈 %u/%u",
                                            (unsigned)st.track_lap_done, (unsigned)st.track_laps);
            else                   snprintf(lbuf, sizeof(lbuf), "不限圈");
            lv_label_set_text(s_home_lap_lbl, lbuf);
            lv_obj_set_style_text_color(s_home_lap_lbl,
                                        (st.stop_reason == 6) ? C_MINT_DARK : C_TEXT, 0);
        }

        static const char *reasons[] = { "", "主动停止", "急停锁定", "遥控超时", "丢线停车", "传感器异常", "停止线停车" };
        if (!st.stm32_online)
        {
            lv_label_set_text(s_home_err_lbl, "主控离线，状态未知");
            lv_obj_set_style_text_color(s_home_err_lbl, C_MUTED, 0);
        }
        else if (st.mode == 0 || st.mode == 3)
        {
            if (st.stop_reason == 0)
            {
                lv_label_set_text(s_home_err_lbl, "就绪  等待发车");
                lv_obj_set_style_text_color(s_home_err_lbl, C_MUTED, 0);
            }
            else if (st.stop_reason == 6)
            {
                char sbuf[40];
                if (st.track_lap_done > 1 && st.track_last_lap_ms > 0)
                {
                    snprintf(sbuf, sizeof(sbuf), "终点  末圈 %lu.%02lus",
                             (unsigned long)(st.track_last_lap_ms / 1000U),
                             (unsigned long)((st.track_last_lap_ms % 1000U) / 10U));
                }
                else
                {
                    snprintf(sbuf, sizeof(sbuf), "到达停止线完成");
                }
                lv_label_set_text(s_home_err_lbl, sbuf);
                lv_obj_set_style_text_color(s_home_err_lbl, C_MINT_DARK, 0);
            }
            else
            {
                lv_label_set_text(s_home_err_lbl, st.stop_reason < 7 ? reasons[st.stop_reason] : "已停止");
                lv_obj_set_style_text_color(s_home_err_lbl, (st.stop_reason >= 2 && st.stop_reason <= 5) ? C_RED : C_TEXT, 0);
            }
        }

        /* 同步右侧按钮视觉状态：巡线中可一键正常停止，锁定时高亮解除急停 */
        bool can_start = st.stm32_online && st.safety_known && !st.estop_locked && st.cal_state == 0;
        if (st.mode == 2)
        {
            lv_label_set_text(s_home_track_lbl, LV_SYMBOL_PAUSE " 停止巡线");
            lv_obj_set_style_bg_color(s_home_track_btn, C_AMBER, 0);
            lv_obj_set_style_text_color(s_home_track_lbl, lv_color_white(), 0);
        }
        else
        {
            lv_label_set_text(s_home_track_lbl, LV_SYMBOL_PLAY " 自动巡线");
            lv_obj_set_style_bg_color(s_home_track_btn, can_start ? C_MINT : C_TRACK_BG, 0);
            lv_obj_set_style_text_color(s_home_track_lbl, can_start ? lv_color_white() : C_MUTED, 0);
        }

        if (st.estop_locked)
        {
            lv_label_set_text(s_home_aux_lbl, "解除急停");
            lv_obj_set_style_bg_color(s_home_aux_btn, C_BLUE, 0);
            lv_obj_set_style_text_color(s_home_aux_lbl, lv_color_white(), 0);
        }
        else
        {
            lv_label_set_text(s_home_aux_lbl, "待机滑行");
            lv_obj_set_style_bg_color(s_home_aux_btn, C_MINT_SOFT, 0);
            lv_obj_set_style_text_color(s_home_aux_lbl, C_TEXT, 0);
        }
    }

    /* 3. 仅刷新当前可见页面 */
    if (s_cal_visible)
    {
        for (int i = 0; i < 8; i++)
        {
            if (!s_cache_valid || st.track_raw[i] != s_ui_cache.track_raw[i])
            {
                char vbuf[8];
                lv_bar_set_value(s_cal_bars[i], st.track_raw[i], LV_ANIM_OFF);
                snprintf(vbuf, sizeof(vbuf), "%u", (unsigned)st.track_raw[i]);
                lv_label_set_text(s_cal_raw_lbls[i], vbuf);
            }
            if (!s_cache_valid || st.track_env[i] != s_ui_cache.track_env[i])
            {
                char ebuf[12];
                snprintf(ebuf, sizeof(ebuf), "底%u", (unsigned)st.track_env[i]);
                lv_label_set_text(s_cal_env_lbls[i], ebuf);
            }
        }
        if (!s_cache_valid || st.track_th != s_ui_cache.track_th)
        {
            char tbuf[20];
            snprintf(tbuf, sizeof(tbuf), "阈值:%u", (unsigned)st.track_th);
            lv_label_set_text(s_cal_th_lbl, tbuf);
        }
        bool cal_hdr_changed = !s_cache_valid ||
                               st.env_cal_active != s_ui_cache.env_cal_active ||
                               st.cal_white_ok != s_ui_cache.cal_white_ok ||
                               st.cal_white_val != s_ui_cache.cal_white_val ||
                               st.cal_black_ok != s_ui_cache.cal_black_ok ||
                               st.cal_black_val != s_ui_cache.cal_black_val;
        if (cal_hdr_changed)
        {
            if (st.env_cal_active)
            {
                lv_label_set_text(s_cal_status_lbl, "采环境中...");
                lv_obj_set_style_text_color(s_cal_status_lbl, C_BLUE, 0);
            }
            else
            {
                char wbuf[8], bbuf[8], sbuf[40];
                if (st.cal_white_ok) snprintf(wbuf, sizeof(wbuf), "%u", (unsigned)st.cal_white_val);
                else                 snprintf(wbuf, sizeof(wbuf), "--");
                if (st.cal_black_ok) snprintf(bbuf, sizeof(bbuf), "%u", (unsigned)st.cal_black_val);
                else                 snprintf(bbuf, sizeof(bbuf), "--");
                snprintf(sbuf, sizeof(sbuf), "白:%s  黑:%s", wbuf, bbuf);
                lv_label_set_text(s_cal_status_lbl, sbuf);
                lv_color_t col = (st.cal_white_ok && st.cal_black_ok) ? C_MINT_DARK
                                 : (st.cal_white_ok || st.cal_black_ok) ? C_TEXT : C_MUTED;
                lv_obj_set_style_text_color(s_cal_status_lbl, col, 0);
            }
        }
    }
    else if (s_active_page == 0)
    {
        if (!s_cache_valid || st.vl_mms != s_ui_cache.vl_mms || st.vr_mms != s_ui_cache.vr_mms)
        {
            char buf[24];
            snprintf(buf, sizeof(buf), "左:%4d", (int)st.vl_mms);
            lv_label_set_text(s_home_vl_lbl, buf);
            snprintf(buf, sizeof(buf), "右:%4d", (int)st.vr_mms);
            lv_label_set_text(s_home_vr_lbl, buf);
            lv_bar_set_value(s_home_vl_bar, st.vl_mms, LV_ANIM_OFF);
            lv_bar_set_value(s_home_vr_bar, st.vr_mms, LV_ANIM_OFF);
        }
        if (!s_cache_valid || st.tl_mms != s_ui_cache.tl_mms || st.tr_mms != s_ui_cache.tr_mms)
        {
            char buf[36];
            snprintf(buf, sizeof(buf), "目标 左:%d   右:%d", (int)st.tl_mms, (int)st.tr_mms);
            lv_label_set_text(s_home_tgt_lbl, buf);
        }
        if (!s_cache_valid || st.track_err != s_ui_cache.track_err || st.track_lost != s_ui_cache.track_lost ||
            st.mode != s_ui_cache.mode || st.stm32_online != s_ui_cache.stm32_online ||
            st.track_last_lap_ms != s_ui_cache.track_last_lap_ms)
        {
            if (st.stm32_online && (st.mode == 1 || st.mode == 2))
            {
                char buf[40];
                if (st.track_lost)
                {
                    snprintf(buf, sizeof(buf), "循迹丢线 (全白)");
                    lv_obj_set_style_text_color(s_home_err_lbl, C_RED, 0);
                }
                else if (st.mode == 2 && st.track_last_lap_ms > 0)
                {
                    snprintf(buf, sizeof(buf), "偏差:%+d  上圈%lu.%02lus",
                             (int)st.track_err,
                             (unsigned long)(st.track_last_lap_ms / 1000U),
                             (unsigned long)((st.track_last_lap_ms % 1000U) / 10U));
                    lv_obj_set_style_text_color(s_home_err_lbl, C_TEXT, 0);
                }
                else
                {
                    snprintf(buf, sizeof(buf), "循迹偏差: %+d", (int)st.track_err);
                    lv_obj_set_style_text_color(s_home_err_lbl, C_TEXT, 0);
                }
                lv_label_set_text(s_home_err_lbl, buf);
            }
            lv_bar_set_value(s_home_err_bar, st.track_err, LV_ANIM_OFF);
        }
    }
    else if (s_active_page == 1)
    {
        for (int i = 0; i < 8; i++)
        {
            if (!s_cache_valid || st.track_raw[i] != s_ui_cache.track_raw[i])
            {
                lv_bar_set_value(s_trk_bars[i], st.track_raw[i], LV_ANIM_OFF);
            }
            bool is_blk = ((st.track_mask & (1U << i)) != 0U);
            bool prev_blk = ((s_ui_cache.track_mask & (1U << i)) != 0U);
            if (!s_cache_valid || is_blk != prev_blk)
            {
                lv_obj_set_style_bg_color(s_trk_dots[i], is_blk ? C_TEXT : C_TRACK_BG, 0);
            }
        }
        if (!s_cache_valid || st.track_mask != s_ui_cache.track_mask || st.track_err != s_ui_cache.track_err)
        {
            char buf[36];
            snprintf(buf, sizeof(buf), "掩码:%02X 偏:%+d", (unsigned)st.track_mask, (int)st.track_err);
            lv_label_set_text(s_trk_info_lbl, buf);
        }
        if (!s_cache_valid || st.track_pol != s_ui_cache.track_pol)
        {
            lv_label_set_text(s_trk_pol_lbl, st.track_pol ? "极性:黑高" : "极性:黑低");
        }
        if (!s_dragging_th && (!s_cache_valid || st.track_th != s_ui_cache.track_th))
        {
            lv_slider_set_value(s_trk_th_slider, st.track_th, LV_ANIM_OFF);
            update_th_visual(st.track_th);
        }
    }
    else if (s_active_page == 2)
    {
        if (!s_dragging_srv &&
            (!s_cache_valid ||
             st.servo_pulse_us != s_ui_cache.servo_pulse_us ||
             st.servo_angle_deg != s_ui_cache.servo_angle_deg))
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "%uus (%+d%%)",
                     (unsigned)st.servo_pulse_us, (int)st.servo_angle_deg);
            lv_label_set_text(s_srv_cur_lbl, buf);
            lv_slider_set_value(s_srv_slider, srv_us_to_pos(st.servo_pulse_us), LV_ANIM_OFF);
        }
        if (!s_cache_valid || st.servo_left_us != s_ui_cache.servo_left_us)
        {
            char buf[20];
            snprintf(buf, sizeof(buf), "左限:%u", (unsigned)st.servo_left_us);
            lv_label_set_text(s_srv_l_lbl, buf);
        }
        if (!s_cache_valid || st.servo_center_us != s_ui_cache.servo_center_us)
        {
            char buf[20];
            snprintf(buf, sizeof(buf), "中位:%u", (unsigned)st.servo_center_us);
            lv_label_set_text(s_srv_c_lbl, buf);
        }
        if (!s_cache_valid || st.servo_right_us != s_ui_cache.servo_right_us)
        {
            char buf[20];
            snprintf(buf, sizeof(buf), "右限:%u", (unsigned)st.servo_right_us);
            lv_label_set_text(s_srv_r_lbl, buf);
        }
    }
    else if (s_active_page == 3)
    {
        if (!s_cache_valid ||
            st.track_speed_mms != s_ui_cache.track_speed_mms ||
            st.remote_max_mms != s_ui_cache.remote_max_mms ||
            st.remote_turn_mms != s_ui_cache.remote_turn_mms ||
            st.track_laps != s_ui_cache.track_laps ||
            memcmp(st.pid_l, s_ui_cache.pid_l, sizeof(st.pid_l)) != 0 ||
            memcmp(st.pid_r, s_ui_cache.pid_r, sizeof(st.pid_r)) != 0 ||
            memcmp(st.pid_s, s_ui_cache.pid_s, sizeof(st.pid_s)) != 0)
        {
            refresh_tune_labels(&st);
        }
    }
    else if (s_active_page == 4)
    {
        if (!s_cache_valid || st.wifi_sta_cnt != s_ui_cache.wifi_sta_cnt ||
            strcmp(st.wifi_ssid, s_ui_cache.wifi_ssid) != 0)
        {
            char buf[80];
            snprintf(buf, sizeof(buf), LV_SYMBOL_WIFI " 热点:%s (%u连)",
                     st.wifi_ssid[0] ? st.wifi_ssid : CAR_WIFI_AP_SSID,
                     (unsigned)st.wifi_sta_cnt);
            lv_label_set_text(s_sys_ble_lbl, buf);
            lv_obj_set_style_text_color(s_sys_ble_lbl, (st.wifi_sta_cnt > 0) ? C_MINT_DARK : C_TEXT, 0);
        }
        if (!s_cache_valid ||
            st.ws_clients != s_ui_cache.ws_clients ||
            strcmp(st.wifi_pass, s_ui_cache.wifi_pass) != 0)
        {
            char buf[96];
            snprintf(buf, sizeof(buf), "密码:%s  网页:%u",
                     st.wifi_pass[0] ? st.wifi_pass : "无密码",
                     (unsigned)st.ws_clients);
            lv_label_set_text(s_sys_pkt_lbl, buf);
        }
        if (!s_cache_valid || st.bat_mv != s_ui_cache.bat_mv ||
            st.bat_pct != s_ui_cache.bat_pct || st.ble_connected != s_ui_cache.ble_connected)
        {
            char buf[56];
            snprintf(buf, sizeof(buf), "3S电池:%u.%02uV (%u%%)  蓝牙:%s",
                     (unsigned)(st.bat_mv / 1000U),
                     (unsigned)((st.bat_mv % 1000U) / 10U),
                     (unsigned)st.bat_pct,
                     st.ble_connected ? "已连" : "广播");
            lv_label_set_text(s_sys_bat_lbl, buf);
        }
        if (!s_cache_valid || st.tel_period_ms != s_ui_cache.tel_period_ms)
        {
            static const uint16_t vals[3] = { 50, 100, 200 };
            for (int i = 0; i < 3; i++)
            {
                bool active = (st.tel_period_ms == vals[i]);
                lv_obj_set_style_bg_color(s_sys_tel_btns[i], active ? C_MINT : C_MINT_SOFT, 0);
                lv_obj_set_style_text_color(s_sys_tel_lbls[i], active ? lv_color_white() : C_TEXT, 0);
            }
        }
    }

    s_ui_cache = st;
    s_cache_valid = true;
}

static uint32_t lvgl_tick_get_cb(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void ui_task(void *arg)
{
    (void)arg;

    lv_init();
    lv_tick_set_cb(lvgl_tick_get_cb);

    lv_display_t *disp = bsp_display_init();
    (void)bsp_touch_init(disp);

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, C_BG, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    build_top_bar(scr);
    build_nav_bar(scr);

    for (uint8_t i = 0; i < 5; i++)
    {
        s_pages[i] = lv_obj_create(scr);
        lv_obj_set_pos(s_pages[i], 0, 28);
        lv_obj_set_size(s_pages[i], LCD_H_RES, 176);
        lv_obj_set_style_bg_opa(s_pages[i], LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(s_pages[i], 0, 0);
        lv_obj_set_style_pad_all(s_pages[i], 0, 0);
        lv_obj_remove_flag(s_pages[i], LV_OBJ_FLAG_SCROLLABLE);
    }

    build_page_home(s_pages[0]);
    build_page_track(s_pages[1]);
    build_page_servo(s_pages[2]);
    build_page_tune(s_pages[3]);
    build_page_sys(s_pages[4]);

    /* 预建红外校准子页，默认隐藏 */
    s_cal_page = lv_obj_create(scr);
    lv_obj_set_pos(s_cal_page, 0, 28);
    lv_obj_set_size(s_cal_page, LCD_H_RES, 176);
    lv_obj_set_style_bg_opa(s_cal_page, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_cal_page, 0, 0);
    lv_obj_set_style_pad_all(s_cal_page, 0, 0);
    lv_obj_remove_flag(s_cal_page, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_cal_page, LV_OBJ_FLAG_HIDDEN);
    build_page_ir_cal(s_cal_page);

    /* 预建 Wi-Fi 热点自定义子页（带软键盘，默认隐藏） */
    s_wifi_page = lv_obj_create(scr);
    lv_obj_set_pos(s_wifi_page, 0, 28);
    lv_obj_set_size(s_wifi_page, LCD_H_RES, LCD_V_RES - 28);
    lv_obj_set_style_bg_color(s_wifi_page, C_BG, 0);
    lv_obj_set_style_bg_opa(s_wifi_page, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_wifi_page, 0, 0);
    lv_obj_set_style_pad_all(s_wifi_page, 0, 0);
    lv_obj_remove_flag(s_wifi_page, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_wifi_page, LV_OBJ_FLAG_HIDDEN);
    build_page_wifi_cfg(s_wifi_page);

    /* 预建扫码连接二维码子页，默认隐藏 */
    s_qr_page = lv_obj_create(scr);
    lv_obj_set_pos(s_qr_page, 0, 28);
    lv_obj_set_size(s_qr_page, LCD_H_RES, LCD_V_RES - 28);
    lv_obj_set_style_bg_color(s_qr_page, C_BG, 0);
    lv_obj_set_style_bg_opa(s_qr_page, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_qr_page, 0, 0);
    lv_obj_set_style_pad_all(s_qr_page, 0, 0);
    lv_obj_remove_flag(s_qr_page, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_qr_page, LV_OBJ_FLAG_HIDDEN);
    build_page_qr(s_qr_page);

    /* 浮动 Toast 提示条 */
    s_toast_box = lv_obj_create(scr);
    lv_obj_set_size(s_toast_box, 300, LV_SIZE_CONTENT);
    lv_obj_align(s_toast_box, LV_ALIGN_TOP_MID, 0, 32);
    lv_obj_set_style_bg_color(s_toast_box, C_TEXT, 0);
    lv_obj_set_style_bg_opa(s_toast_box, LV_OPA_90, 0);
    lv_obj_set_style_border_width(s_toast_box, 0, 0);
    lv_obj_set_style_radius(s_toast_box, 13, 0);
    lv_obj_set_style_pad_hor(s_toast_box, 14, 0);
    lv_obj_set_style_pad_ver(s_toast_box, 4, 0);
    lv_obj_remove_flag(s_toast_box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);

    s_toast_lbl = lv_label_create(s_toast_box);
    lv_label_set_text(s_toast_lbl, "");
    lv_obj_set_width(s_toast_lbl, 270);
    lv_obj_set_style_text_align(s_toast_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_toast_lbl, &ui_font_cn_12, 0);
    lv_obj_set_style_text_color(s_toast_lbl, lv_color_white(), 0);
    lv_obj_center(s_toast_lbl);

    select_page(0);
    select_tune_tab(0);

    lv_timer_create(ui_refresh_timer_cb, 50, NULL);
    ESP_LOGI(TAG, "Chinese mint-green LVGL 9 UI running on Core 1");

    while (1)
    {
        uint32_t wait_ms = lv_timer_handler();
        if (wait_ms < 2U) wait_ms = 2U;
        if (wait_ms > 15U) wait_ms = 15U;
        vTaskDelay(pdMS_TO_TICKS(wait_ms));
    }
}

void app_ui_start(void)
{
    xTaskCreatePinnedToCore(ui_task, "lvgl_ui", 8192, NULL, 5, NULL, 1);
}
