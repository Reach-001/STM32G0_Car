/**
 * @file    app_control.c
 * @brief   阿克曼前轮舵机转向 + 后双轮独立速度闭环 PID + 电子差速实现
 *
 * 阿克曼运动学 (L = 125.0mm, W = 125.6mm, delta_max = 40°):
 *   delta = (steer_pct / 100) * delta_max   (负=左转, 正=右转)
 *   k     = (W * tan(delta)) / (2 * L)
 *   v_L   = v * (1 + k)                     (右转时左轮为外侧轮加速)
 *   v_R   = v * (1 - k)                     (右转时右轮为内侧轮减速)
 *   超限时双轮等比例缩放，严格保持阿克曼内外轮速比与转弯半径。
 */

#include "app_control.h"
#include "app_param.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include <math.h>
#include <string.h>

typedef struct
{
    float integral;
    float last_error;
} pid_runtime_t;

static pid_runtime_t       s_pid_vel_l;
static pid_runtime_t       s_pid_vel_r;
static pid_runtime_t       s_pid_steer;
static app_control_state_t s_ctrl;

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int16_t clamp_i16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (int16_t)v;
}

static float pid_step(pid_runtime_t *rt,
                      float kp,
                      float ki,
                      float kd,
                      float integral_max,
                      float output_max,
                      float error)
{
    rt->integral = clamp_f(rt->integral + error, -integral_max, integral_max);
    float deriv = error - rt->last_error;
    rt->last_error = error;

    float out = kp * error + ki * rt->integral + kd * deriv;
    return clamp_f(out, -output_max, output_max);
}

void app_control_init(void)
{
    memset(&s_ctrl, 0, sizeof(s_ctrl));
    app_control_reset();
}

void app_control_reset(void)
{
    memset(&s_pid_vel_l, 0, sizeof(s_pid_vel_l));
    memset(&s_pid_vel_r, 0, sizeof(s_pid_vel_r));
    memset(&s_pid_steer, 0, sizeof(s_pid_steer));
    s_ctrl.target_vl_mms = 0;
    s_ctrl.target_vr_mms = 0;
    s_ctrl.steer_pct = 0;
    s_ctrl.pwm_l = 0;
    s_ctrl.pwm_r = 0;
}

void app_control_set_target_wheel_mms(int16_t left_mms, int16_t right_mms)
{
    s_ctrl.target_vl_mms = clamp_i16(left_mms, -SPEED_LIMIT_MAX_MMS, SPEED_LIMIT_MAX_MMS);
    s_ctrl.target_vr_mms = clamp_i16(right_mms, -SPEED_LIMIT_MAX_MMS, SPEED_LIMIT_MAX_MMS);
}

void app_control_apply_ackermann(float v_center_mms, float steer_pct)
{
    steer_pct = clamp_f(steer_pct, -100.0f, 100.0f);
    s_ctrl.steer_pct = (int16_t)lroundf(steer_pct);

    /* 1. 驱动前轮舵机（底层严格限制在标定好的左右限位之间） */
    bsp_servo_set_ratio(s_ctrl.steer_pct);

    /* 2. 阿克曼后轮电子差速计算 */
    float delta_rad = (steer_pct / 100.0f) * ACKERMANN_MAX_STEER_DEG * ACKERMANN_DEG2RAD;
    float diff_k = (ACKERMANN_TRACK_WIDTH_MM * tanf(delta_rad)) / (2.0f * ACKERMANN_WHEELBASE_MM);

    float vl_f = v_center_mms * (1.0f + diff_k);
    float vr_f = v_center_mms * (1.0f - diff_k);

    /* 3. 等比例限幅，保证高速过弯不破坏内外轮速比 */
    float peak = fmaxf(fabsf(vl_f), fabsf(vr_f));
    if (peak > (float)SPEED_LIMIT_MAX_MMS)
    {
        float scale = (float)SPEED_LIMIT_MAX_MMS / peak;
        vl_f *= scale;
        vr_f *= scale;
    }

    app_control_set_target_wheel_mms((int16_t)lroundf(vl_f), (int16_t)lroundf(vr_f));
}

void app_control_set_remote_csv(int16_t speed_pct, int16_t angle_deg)
{
    const app_param_t *p = app_param_get();
    speed_pct = clamp_i16(speed_pct, -100, 100);
    angle_deg = clamp_i16(angle_deg, -45, 45);

    /* angle_deg ∈ [-45, +45] 线性映射至左右限位 [-100%, +100%] */
    float v_center = ((float)speed_pct * (float)p->remote_max_speed_mms) / 100.0f;
    float steer_pct = ((float)angle_deg * 100.0f) / 45.0f;

    app_control_apply_ackermann(v_center, steer_pct);
}

void app_control_compute_track_targets(int16_t track_error)
{
    const app_param_t *p = app_param_get();

    /* track_error < 0 黑线在左 -> 左打舵 (steer < 0); track_error > 0 黑线在右 -> 右打舵 (steer > 0) */
    float steer_pct = pid_step(&s_pid_steer,
                               p->steer_kp,
                               p->steer_ki,
                               p->steer_kd,
                               PID_STEER_INTEGRAL_MAX,
                               PID_STEER_OUTPUT_MAX,
                               (float)track_error);

    app_control_apply_ackermann((float)p->track_speed_mms, steer_pct);
}

void app_control_update_10ms(bool output_active)
{
    /* 1. 读取编码器并轻度一阶低通滤波更新双轮实测速度 (mm/s)，抑制脉冲量化抖动 */
    int32_t dl = bsp_encoder_get_delta(ENCODER_LEFT);
    int32_t dr = bsp_encoder_get_delta(ENCODER_RIGHT);
    float raw_vl = bsp_encoder_delta_to_mms(dl, TASK_CONTROL_PERIOD_MS);
    float raw_vr = bsp_encoder_delta_to_mms(dr, TASK_CONTROL_PERIOD_MS);
    s_ctrl.meas_vl_mms = 0.65f * raw_vl + 0.35f * s_ctrl.meas_vl_mms;
    s_ctrl.meas_vr_mms = 0.65f * raw_vr + 0.35f * s_ctrl.meas_vr_mms;
    if (dl == 0 && fabsf(s_ctrl.meas_vl_mms) < 5.0f) s_ctrl.meas_vl_mms = 0.0f;
    if (dr == 0 && fabsf(s_ctrl.meas_vr_mms) < 5.0f) s_ctrl.meas_vr_mms = 0.0f;

    if (!output_active)
    {
        s_ctrl.pwm_l = 0;
        s_ctrl.pwm_r = 0;
        return;
    }

    const app_param_t *p = app_param_get();

    /* 2. 左轮独立速度 PID */
    if (s_ctrl.target_vl_mms == 0 && s_ctrl.meas_vl_mms > -25.0f && s_ctrl.meas_vl_mms < 25.0f)
    {
        s_pid_vel_l.integral = 0.0f;
        s_pid_vel_l.last_error = 0.0f;
        s_ctrl.pwm_l = 0;
    }
    else
    {
        float err_l = (float)s_ctrl.target_vl_mms - s_ctrl.meas_vl_mms;
        float out_l = pid_step(&s_pid_vel_l,
                               p->vel_l_kp,
                               p->vel_l_ki,
                               p->vel_l_kd,
                               PID_VEL_INTEGRAL_MAX,
                               (float)MOTOR_PWM_MAX,
                               err_l);
        s_ctrl.pwm_l = (int16_t)out_l;
    }

    /* 3. 右轮独立速度 PID */
    if (s_ctrl.target_vr_mms == 0 && s_ctrl.meas_vr_mms > -25.0f && s_ctrl.meas_vr_mms < 25.0f)
    {
        s_pid_vel_r.integral = 0.0f;
        s_pid_vel_r.last_error = 0.0f;
        s_ctrl.pwm_r = 0;
    }
    else
    {
        float err_r = (float)s_ctrl.target_vr_mms - s_ctrl.meas_vr_mms;
        float out_r = pid_step(&s_pid_vel_r,
                               p->vel_r_kp,
                               p->vel_r_ki,
                               p->vel_r_kd,
                               PID_VEL_INTEGRAL_MAX,
                               (float)MOTOR_PWM_MAX,
                               err_r);
        s_ctrl.pwm_r = (int16_t)out_r;
    }

    /* 4. 输出至 CP2119 慢衰减（电子刹车）PWM */
    bsp_motor_set_pwm_both(s_ctrl.pwm_l, s_ctrl.pwm_r);
}

const app_control_state_t *app_control_get_state(void)
{
    return &s_ctrl;
}
