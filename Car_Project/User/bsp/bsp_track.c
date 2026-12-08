/**
 * @file    bsp_track.c
 * @brief   8 路 ADS7830 循迹非阻塞采样 + 自动环境光均值校准 + 白底/黑底定点定阈值实现
 *
 * 工作机制:
 *   1. 正常运行 (ir_active == true):
 *      MOS 常亮，每 1ms 采 2 路 -> 4ms (250Hz) 刷新一帧 8 路，
 *      实时扣除各路环境光均值: raw[i] = max(0, lit[i] - env_base[i])。
 *   2. 自动环境光校准 (bsp_track_start_env_cal):
 *      自动关 MOS -> 等 20ms 放电稳定 -> 每路连续采 16 次求均值写入 env_base[0..7]
 *      -> 自动恢复开 MOS -> 触发 env_just_done 事件通知协议层上报。
 *   3. 白底/黑底定点采阈值 (bsp_track_start_white_cal / bsp_track_start_black_cal):
 *      - 放白底点「采白底」: 连采 16 帧求各路均值，取中间 6 路截尾均值记为白底值。
 *      - 放黑底/黑线点「采黑底」: 连采 16 帧求各路均值，取最暗 2 路均值（黑低时取最小 2 路，
 *        同时兼容整块黑底与单条黑线）记为黑底值。
 *      - 白底与黑底均采集完成后自动计算中点阈值 (white + black) / 2 并立即生效。
 */

#include "bsp_track.h"
#include "bsp_ads7830.h"
#include "bsp_mos.h"
#include <string.h>

static const int16_t s_track_weights[TRACK_SENSOR_NUM] = TRACK_WEIGHT_LIST;

static ads7830_dev_t    s_ads;
static bsp_track_data_t s_data;

static uint8_t s_threshold = TRACK_DEFAULT_THRESHOLD;
static bool    s_black_is_high = (TRACK_DEFAULT_BLACK_IS_HIGH != 0U);
static bool    s_sub_env = true;
static bool    s_ir_active = false;

static uint8_t s_ch_cursor = 0U;
static uint8_t s_fail_skip = 0U;

/* 自动校准状态机变量 */
static bsp_track_cal_state_t s_cal_state = TRACK_CAL_IDLE;
static uint16_t              s_cal_timer_ms = 0U;
static uint16_t              s_cal_sum[TRACK_SENSOR_NUM];
static uint8_t               s_cal_sample_cnt = 0U;
static bool                  s_white_valid = false;
static uint8_t               s_white_val = 0U;
static bool                  s_black_valid = false;
static uint8_t               s_black_val = 0U;
static bsp_track_cal_event_t s_cal_evt;

volatile uint8_t g_i2c1_scan_addrs[8] = {0};
volatile uint8_t g_i2c1_scan_cnt = 0U;

static bool track_probe_ads7830(bool full_scan_on_fail)
{
    static const uint8_t cand[4] = { 0x4BU, 0x48U, 0x49U, 0x4AU };

    for (uint8_t i = 0U; i < 4U; i++)
    {
        s_ads.addr_7bit = cand[i];
        if (bsp_ads7830_is_ready(&s_ads) == ADS7830_STATUS_OK)
        {
            return true;
        }
    }

    if (full_scan_on_fail)
    {
        uint8_t found = 0U;
        for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
        {
            s_ads.addr_7bit = addr;
            if (bsp_ads7830_is_ready(&s_ads) == ADS7830_STATUS_OK)
            {
                if (found < 8U)
                {
                    g_i2c1_scan_addrs[found] = addr;
                }
                found++;
            }
        }
        g_i2c1_scan_cnt = found;
    }

    s_ads.addr_7bit = ADS7830_I2C_ADDR;
    return false;
}

static void track_recompute_metrics(void)
{
    int32_t sum_weight = 0;
    int32_t count = 0;
    uint8_t mask = 0U;

    for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
    {
        bool is_black = s_black_is_high
                            ? (s_data.raw[i] > s_threshold)
                            : (s_data.raw[i] < s_threshold);
        s_data.digital[i] = is_black ? 1U : 0U;
        if (is_black)
        {
            mask |= (uint8_t)(1U << i);
            sum_weight += s_track_weights[i];
            count++;
        }
    }

    s_data.mask = mask;
    s_data.lost = (count == 0);
    s_data.cross = (count >= (int32_t)((TRACK_SENSOR_NUM * 2U) / 3U));
    if ((mask & TRACK_STOP_LINE_MASK) == TRACK_STOP_LINE_MASK)
    {
        /* 后排 6 路全黑正在过横线/停止线，强制偏差回 0，避免靠前的 CH0/CH7 单侧先离线拉偏车身 */
        s_data.error = 0;
    }
    else if (((mask & 0x81U) == 0x01U) && (count > 1))
    {
        /* 左前探头 CH0 单侧触发（排除 CH0+CH7 同时压横线）：优先按前排抢舵，不被仍在直道上的后排稀释 */
        int16_t avg = (int16_t)(sum_weight / count);
        s_data.error = (avg < -85) ? avg : -85;
    }
    else if (((mask & 0x81U) == 0x80U) && (count > 1))
    {
        /* 右前探头 CH7 单侧触发（排除 CH0+CH7 同时压横线）：优先按前排抢舵 */
        int16_t avg = (int16_t)(sum_weight / count);
        s_data.error = (avg > 85) ? avg : 85;
    }
    else
    {
        s_data.error = (count > 0) ? (int16_t)(sum_weight / count) : 0;
    }
}

static bool track_read_pair(uint8_t *dst_array)
{
    for (uint8_t k = 0U; k < 2U; k++)
    {
        uint8_t ch = s_ch_cursor;
        uint8_t val = 0U;

        if (bsp_ads7830_read_single(&s_ads, ch, ADS7830_DEFAULT_POWER_MODE, &val) != ADS7830_STATUS_OK)
        {
            s_data.ready = false;
            s_fail_skip = TRACK_FAIL_SKIP_TICKS;
            s_ch_cursor = 0U;
            return false;
        }

        dst_array[ch] = val;
        s_ch_cursor++;
        if (s_ch_cursor >= TRACK_SENSOR_NUM)
        {
            s_ch_cursor = 0U;
            break;
        }
    }
    return true;
}

static void track_sort_u8(uint8_t *arr, uint8_t len)
{
    for (uint8_t i = 0U; i < len; i++)
    {
        for (uint8_t j = (uint8_t)(i + 1U); j < len; j++)
        {
            if (arr[j] < arr[i])
            {
                uint8_t tmp = arr[i];
                arr[i] = arr[j];
                arr[j] = tmp;
            }
        }
    }
}

static void track_finish_surface_cal(bool is_white)
{
    uint8_t sorted[TRACK_SENSOR_NUM];
    for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
    {
        sorted[i] = (uint8_t)((s_cal_sum[i] + (TRACK_ENV_CAL_SAMPLES / 2U)) / TRACK_ENV_CAL_SAMPLES);
    }
    track_sort_u8(sorted, TRACK_SENSOR_NUM);

    uint8_t val = 0U;
    if (is_white)
    {
        /* 白底：8 路均在白面，取去掉极值后的中间 6 路均值，防边缘单路干扰 */
        uint16_t sum6 = 0U;
        for (uint8_t i = 1U; i <= 6U; i++)
        {
            sum6 += sorted[i];
        }
        val = (uint8_t)((sum6 + 3U) / 6U);
        s_white_valid = true;
        s_white_val = val;
        s_cal_evt.white_just_done = true;
        s_cal_evt.white_val = val;
    }
    else
    {
        /* 黑底/窄黑线：取最暗单路，避免窄黑线仅压满 1 路时被相邻白面通道拉高阈值 */
        val = s_black_is_high ? sorted[TRACK_SENSOR_NUM - 1U] : sorted[0];
        s_black_valid = true;
        s_black_val = val;
        s_cal_evt.black_just_done = true;
        s_cal_evt.black_val = val;
    }

    s_cal_state = TRACK_CAL_IDLE;

    /* 若白底与黑底均已采集，立即自动计算并应用最佳中点阈值 */
    if (s_white_valid && s_black_valid)
    {
        uint8_t mn = (s_white_val < s_black_val) ? s_white_val : s_black_val;
        uint8_t mx = (s_white_val > s_black_val) ? s_white_val : s_black_val;
        s_cal_evt.th_just_done = true;
        s_cal_evt.th_min = mn;
        s_cal_evt.th_max = mx;

        if ((uint8_t)(mx - mn) >= TRACK_TH_CAL_MIN_CONTRAST)
        {
            s_cal_evt.th_ok = true;
            s_cal_evt.th_result = (uint8_t)(((uint16_t)mn + (uint16_t)mx) / 2U);
            s_threshold = s_cal_evt.th_result;
            track_recompute_metrics();
        }
        else
        {
            s_cal_evt.th_ok = false;
            s_cal_evt.th_result = s_threshold;
        }
    }
}

void bsp_track_init(void)
{
    memset(&s_data, 0, sizeof(s_data));
    memset(&s_cal_evt, 0, sizeof(s_cal_evt));
    bsp_ads7830_init(&s_ads, &hi2c1, ADS7830_I2C_ADDR, ADS7830_I2C_TIMEOUT_MS);
    s_data.ready = track_probe_ads7830(true);
    s_fail_skip = s_data.ready ? 0U : TRACK_FAIL_SKIP_TICKS;
    s_ir_active = false;
    s_cal_state = TRACK_CAL_IDLE;
    bsp_mos_set(false);
}

void bsp_track_set_config(uint8_t threshold, bool black_is_high, bool sub_env)
{
    s_threshold = threshold;
    s_black_is_high = black_is_high;
    s_sub_env = sub_env;
    track_recompute_metrics();
}

void bsp_track_set_env_base(const uint8_t env[TRACK_SENSOR_NUM])
{
    if (env == NULL)
    {
        return;
    }
    memcpy(s_data.env_base, env, TRACK_SENSOR_NUM);
}

void bsp_track_clear_env_base(void)
{
    memset(s_data.env_base, 0, TRACK_SENSOR_NUM);
    /* 环境底噪清零后，清空旧的白底/黑底缓存避免混用 */
    s_white_valid = false;
    s_black_valid = false;
}

void bsp_track_set_ir_active(bool active)
{
    s_ir_active = active;
    if (s_cal_state == TRACK_CAL_IDLE)
    {
        bsp_mos_set(active);
    }
}

bool bsp_track_is_ir_active(void)
{
    return s_ir_active;
}

bool bsp_track_start_env_cal(void)
{
    if (s_cal_state != TRACK_CAL_IDLE) return false;
    if (!s_data.ready)
    {
        s_data.ready = track_probe_ads7830(false);
        if (!s_data.ready)
        {
            return false;
        }
    }

    memset(s_cal_sum, 0, sizeof(s_cal_sum));
    s_cal_sample_cnt = 0U;
    s_ch_cursor = 0U;
    s_cal_timer_ms = TRACK_ENV_CAL_SETTLE_MS;
    s_cal_state = TRACK_CAL_ENV_RUNNING;

    /* 第一步：自动关红外灯，等光敏管稳定后采集 16 轮纯环境光 */
    bsp_mos_set(false);
    return true;
}

static bool track_start_surface_cal(bsp_track_cal_state_t target_state)
{
    if (s_cal_state != TRACK_CAL_IDLE) return false;
    if (!s_data.ready)
    {
        s_data.ready = track_probe_ads7830(false);
        if (!s_data.ready)
        {
            return false;
        }
    }

    memset(s_cal_sum, 0, sizeof(s_cal_sum));
    s_cal_sample_cnt = 0U;
    s_ch_cursor = 0U;
    /* 检查实际物理 MOS 状态而非 s_ir_active，避免从环境校准(已关灯)切换时跳过稳定期 */
    s_cal_timer_ms = bsp_mos_is_on() ? 0U : TRACK_ENV_CAL_SETTLE_MS;
    s_ir_active = true;
    bsp_mos_set(true);
    s_cal_state = target_state;
    return true;
}

bool bsp_track_start_white_cal(void)
{
    return track_start_surface_cal(TRACK_CAL_WHITE_RUNNING);
}

bool bsp_track_start_black_cal(void)
{
    return track_start_surface_cal(TRACK_CAL_BLACK_RUNNING);
}

bsp_track_cal_state_t bsp_track_get_cal_state(void)
{
    return s_cal_state;
}

bool bsp_track_pop_cal_event(bsp_track_cal_event_t *out)
{
    if (out == NULL ||
        (!s_cal_evt.env_just_done && !s_cal_evt.env_failed &&
         !s_cal_evt.white_just_done && !s_cal_evt.white_failed &&
         !s_cal_evt.black_just_done && !s_cal_evt.black_failed &&
         !s_cal_evt.th_just_done))
    {
        return false;
    }
    *out = s_cal_evt;
    memset(&s_cal_evt, 0, sizeof(s_cal_evt));
    return true;
}

void bsp_track_step_1ms(void)
{
    if (!s_data.ready)
    {
        if (s_fail_skip > 0U)
        {
            s_fail_skip--;
            return;
        }
        s_data.ready = track_probe_ads7830(false);
        if (!s_data.ready)
        {
            s_fail_skip = TRACK_FAIL_SKIP_TICKS;
            return;
        }
    }

    /* 状态 1：自动环境光校准（关灯稳定 -> 采 16 次均值 -> 自动开灯） */
    if (s_cal_state == TRACK_CAL_ENV_RUNNING)
    {
        if (s_cal_timer_ms > 0U)
        {
            s_cal_timer_ms--;
            return;
        }

        static uint8_t tmp_frame[TRACK_SENSOR_NUM];
        if (!track_read_pair(tmp_frame))
        {
            s_cal_state = TRACK_CAL_IDLE;
            s_cal_evt.env_failed = true;
            bsp_mos_set(s_ir_active);
            return;
        }

        if (s_ch_cursor == 0U)
        {
            for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
            {
                s_cal_sum[i] += tmp_frame[i];
            }
            s_cal_sample_cnt++;

            if (s_cal_sample_cnt >= TRACK_ENV_CAL_SAMPLES)
            {
                for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
                {
                    s_data.env_base[i] = (uint8_t)((s_cal_sum[i] + (TRACK_ENV_CAL_SAMPLES / 2U)) / TRACK_ENV_CAL_SAMPLES);
                }
                /* 环境底噪更新后，清空旧的白底/黑底缓存避免混用 */
                s_white_valid = false;
                s_black_valid = false;
                s_ir_active = true;
                bsp_mos_set(true);
                s_cal_state = TRACK_CAL_IDLE;
                s_cal_evt.env_just_done = true;
            }
        }
        return;
    }

    /* 非校准模式下，如果红外关闭则保持低功耗不输出伪反射值 */
    if (!s_ir_active && s_cal_state == TRACK_CAL_IDLE)
    {
        bsp_mos_set(false);
        return;
    }

    /* 白底/黑底校准等待红外稳定 */
    if ((s_cal_state == TRACK_CAL_WHITE_RUNNING || s_cal_state == TRACK_CAL_BLACK_RUNNING) &&
        s_cal_timer_ms > 0U)
    {
        bsp_mos_set(true);
        s_cal_timer_ms--;
        return;
    }

    /* 正常开灯采样 / 白底黑底定点采均值 (4ms 完成 8 路 = 250Hz) */
    bsp_mos_set(true);
    if (!track_read_pair(s_data.lit))
    {
        if (s_cal_state == TRACK_CAL_WHITE_RUNNING)
        {
            s_cal_evt.white_failed = true;
            s_cal_state = TRACK_CAL_IDLE;
        }
        else if (s_cal_state == TRACK_CAL_BLACK_RUNNING)
        {
            s_cal_evt.black_failed = true;
            s_cal_state = TRACK_CAL_IDLE;
        }
        return;
    }

    if (s_ch_cursor == 0U)
    {
        for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
        {
            if (s_sub_env)
            {
                s_data.raw[i] = (s_data.lit[i] > s_data.env_base[i])
                                    ? (uint8_t)(s_data.lit[i] - s_data.env_base[i])
                                    : 0U;
            }
            else
            {
                s_data.raw[i] = s_data.lit[i];
            }
        }
        track_recompute_metrics();

        if (s_cal_state == TRACK_CAL_WHITE_RUNNING || s_cal_state == TRACK_CAL_BLACK_RUNNING)
        {
            for (uint8_t i = 0U; i < TRACK_SENSOR_NUM; i++)
            {
                s_cal_sum[i] += s_data.raw[i];
            }
            s_cal_sample_cnt++;
            if (s_cal_sample_cnt >= TRACK_ENV_CAL_SAMPLES)
            {
                track_finish_surface_cal(s_cal_state == TRACK_CAL_WHITE_RUNNING);
            }
        }
    }
}

const bsp_track_data_t *bsp_track_get_data(void)
{
    return &s_data;
}
