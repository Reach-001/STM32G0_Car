#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_car.h"
#include "app_control.h"
#include "app_protocol.h"
#include "app_param.h"
#include "app_scheduler.h"
#include "bsp_track.h"
#include "bsp_io.h"
#include "bsp_battery.h"
#include "bsp_encoder.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "bsp_flash_param.h"
#include "bsp_uart_link.h"

static bsp_track_data_t track = {.ready = true};
static bsp_battery_info_t battery;
static bsp_track_cal_state_t cal;
static bool ir;
static uint16_t servo = 1500;
static unsigned writes;
static const char *rx = "";
static char tx[16384];
static bsp_key_event_t key_event[BSP_KEY_COUNT];
void bsp_io_init(void) {}
void bsp_led_set(uint8_t i, bool on) {(void)i;(void)on;}
void bsp_key_scan_10ms(void) {}
bsp_key_event_t bsp_key_pop_event(bsp_key_id_t id) {bsp_key_event_t e=key_event[id];key_event[id]=0;return e;}
void bsp_mos_init(void) {}
void bsp_motor_init(void) {}
void bsp_motor_coast_all(void) {}
void bsp_motor_brake_all(void) {}
void bsp_motor_set_pwm_both(int16_t l,int16_t r) {(void)l;(void)r;}
void bsp_servo_init(void) {}
void bsp_servo_set_cal(uint16_t l,uint16_t c,uint16_t r) {(void)l;(void)c;(void)r;}
void bsp_servo_set_pulse_us(uint16_t us) {servo=us;}
void bsp_servo_set_ratio(int16_t pct) {(void)pct;}
void bsp_servo_disable(void) {}
uint16_t bsp_servo_get_pulse_us(void) {return servo;}
int16_t bsp_servo_get_ratio_pct(void) {return 0;}
void bsp_encoder_init(void) {}
int32_t bsp_encoder_get_delta(bsp_encoder_id_t id) {(void)id;return 0;}
float bsp_encoder_delta_to_mms(int32_t d,uint32_t ms) {(void)d;(void)ms;return 0;}
void bsp_battery_init(void) {}
void bsp_battery_poll(void) {}
const bsp_battery_info_t *bsp_battery_get_info(void) {return &battery;}
void bsp_track_init(void) {cal=TRACK_CAL_IDLE;}
void bsp_track_set_config(uint8_t t,bool p,bool d) {(void)t;(void)p;(void)d;}
void bsp_track_set_env_base(const uint8_t env[8]) {memcpy(track.env_base,env,8);}
void bsp_track_clear_env_base(void) {memset(track.env_base,0,8);}
void bsp_track_set_ir_active(bool active) {ir=active;}
bool bsp_track_is_ir_active(void) {return ir;}
bool bsp_track_start_env_cal(void) {cal=TRACK_CAL_ENV_RUNNING;return true;}
bool bsp_track_start_white_cal(void) {cal=TRACK_CAL_WHITE_RUNNING;return true;}
bool bsp_track_start_black_cal(void) {cal=TRACK_CAL_BLACK_RUNNING;return true;}
bsp_track_cal_state_t bsp_track_get_cal_state(void) {return cal;}
bool bsp_track_pop_cal_event(bsp_track_cal_event_t *out) {(void)out;return false;}
void bsp_track_step_1ms(void) {}
const bsp_track_data_t *bsp_track_get_data(void) {return &track;}
void bsp_uart_link_init(void) {}
bool bsp_uart_link_read_byte(uint8_t *b) {if(!*rx)return false;*b=(uint8_t)*rx++;return true;}
uint16_t bsp_uart_link_write_str(const char *s) {assert(strlen(tx)+strlen(s)<sizeof(tx));strcat(tx,s);return (uint16_t)strlen(s);}
bool bsp_flash_param_read(void *p,size_t n) {(void)p;(void)n;return false;}
bool bsp_flash_param_write(const void *p,size_t n) {(void)p;(void)n;writes++;return true;}

static void command(const char *s) {tx[0]=0;rx=s;while(*rx)app_protocol_poll();}
static void tick(unsigned ms) {for(unsigned i=0;i<ms;i++){app_scheduler_tick_isr();app_car_poll();}}
static void stopped(void) {command("0,0\n");tick(350);assert(app_car_get_mode()==CAR_MODE_IDLE);}

int main(void)
{
    app_car_init();
    command("60,0\n");assert(app_car_get_mode()==CAR_MODE_REMOTE);
    command("S\n");assert(app_car_is_estop_locked());
    for(int i=0;i<10;i++)command("60,0\n");
    assert(app_car_get_mode()==CAR_MODE_BRAKING);
    command("MODE,0\n");assert(app_car_get_mode()==CAR_MODE_BRAKING);
    command("ARM\n");assert(strstr(tx,"ERR,STOP_FIRST"));
    tick(350);command("60,0\n");assert(app_car_get_mode()==CAR_MODE_IDLE);
    command("MODE,2\n");assert(strstr(tx,"ERR,LOCKED"));
    command("ARM\n");assert(strstr(tx,"OK,ARM"));assert(app_car_get_mode()==CAR_MODE_IDLE);
    command("60,0\n");assert(app_car_get_mode()==CAR_MODE_REMOTE);
    for(int i=0;i<12;i++){command("HB\nPING\n");tick(100);}
    assert(app_car_is_estop_locked());assert(app_car_get_stop_reason()==3);
    tick(350);command("ARM\n");
    command("60,0\n");
    command("CAL,ENV\n");assert(strstr(tx,"ERR,STOP_FIRST"));assert(cal==TRACK_CAL_IDLE);
    unsigned before=writes;command("SAVE\n");assert(writes==before);assert(strstr(tx,"ERR,STOP_FIRST"));
    command("RESET,PARAM\n");assert(strstr(tx,"ERR,STOP_FIRST"));
    stopped();command("CAL,ENV\n");assert(cal==TRACK_CAL_ENV_RUNNING);
    command("60,0\n");assert(app_car_get_mode()==CAR_MODE_IDLE);
    command("MODE,2\n");assert(strstr(tx,"ERR,BUSY"));
    command("CAL,BLACK\n");assert(strstr(tx,"ERR,STOP_FIRST"));assert(cal==TRACK_CAL_ENV_RUNNING);
    cal=TRACK_CAL_IDLE;
    app_param_t *p=app_param_get_mut();p->servo_left_us=1850;p->track_threshold=87;p->track_env_base[0]=13;p->vel_l_kp=8;
    command("RESET,PARAM\n");assert(strstr(tx,"OK,RESET"));assert(p->servo_left_us==1850 && p->track_threshold==87 && p->track_env_base[0]==13);assert(p->vel_l_kp==DEFAULT_PID_VEL_KP);
    command("SRV,US,1400\nSRV,CAL,L\n");assert(strstr(tx,"ERR,SRV,CAL"));assert(p->servo_left_us==1850);
    command("SAVE\n");assert(writes==before+1);assert(strstr(tx,"OK,SAVE"));
    command("S\n");tick(350);key_event[BSP_KEY_1]=BSP_KEY_EVT_SHORT_PRESS;tick(10);
    assert(!app_car_is_estop_locked());assert(app_car_get_mode()==CAR_MODE_IDLE);
    key_event[BSP_KEY_1]=BSP_KEY_EVT_SHORT_PRESS;tick(10);assert(app_car_get_mode()==CAR_MODE_TRACK);

    /* 停止线（8 路全黑）与多圈计数回归测试 */
    stopped();
    assert(app_param_get()->track_laps == 1);
    command("TRK,LAPS,100\n");assert(strstr(tx,"ERR,TRK"));
    command("TRK,LAPS,-1\n");assert(strstr(tx,"ERR,TRK"));
    command("GET,PARAM\n");assert(strstr(tx,"PARAM,TRK,87,0,1,0,100,1"));

    /* 场景 1：车头压在停止线上发车，不应在起跑阶段误停；离开后再压满 12ms 才停 */
    track.ready = true; track.lost = false; track.mask = 0xFF; track.error = 0;
    command("MODE,2\n");assert(app_car_get_mode()==CAR_MODE_TRACK);
    tick(120);assert(app_car_get_mode()==CAR_MODE_TRACK);assert(app_car_get_lap_count()==0);
    /* 离开停止线后进入布防，短时 5ms 干扰不触发 */
    track.mask = 0x18; tick(60);
    track.mask = 0xFF; tick(5); track.mask = 0x18; tick(20);
    assert(app_car_get_mode()==CAR_MODE_TRACK);assert(app_car_get_lap_count()==0);
    /* 完整通过停止线（>=12ms）触发第 1 圈完成并刹停，且不锁定急停；验证计时冻结 */
    tx[0] = 0; track.mask = 0xFF; tick(15);
    assert(app_car_get_mode()==CAR_MODE_BRAKING);
    assert(app_car_get_stop_reason()==6);
    assert(app_car_get_lap_count()==1);
    assert(!app_car_is_estop_locked());
    uint32_t lap1_ms = app_car_get_track_elapsed_ms();
    assert(lap1_ms >= 210 && lap1_ms <= 225);
    assert(app_car_get_last_lap_ms() == lap1_ms);
    assert(strstr(tx,"SAFE,0,0,6,1,1,"));
    tick(350);assert(app_car_get_mode()==CAR_MODE_IDLE);
    /* 停机后成绩计时必须冻结保持不变 */
    assert(app_car_get_track_elapsed_ms() == lap1_ms);

    /* 场景 2：设置 2 圈，第 1 次过线不停车且冷却期内不重复计数，第 2 次过线停车并分别记录总时与末圈用时 */
    command("TRK,LAPS,2\n");assert(strstr(tx,"OK,TRK"));assert(app_param_get()->track_laps==2);
    track.mask = 0x18;
    command("MODE,2\n");tick(100);
    track.mask = 0xFF; tick(20);
    assert(app_car_get_mode()==CAR_MODE_TRACK);assert(app_car_get_lap_count()==1);
    uint32_t first_lap_ms = app_car_get_last_lap_ms();
    assert(first_lap_ms >= 105 && first_lap_ms <= 120);
    /* 冷却期内持续/抖动全黑不得误计第 2 圈；巡线中重复收到 MODE,2 不得清零圈数与计时 */
    command("MODE,2\n");
    assert(app_car_get_mode()==CAR_MODE_TRACK);assert(app_car_get_lap_count()==1);
    assert(app_car_get_track_elapsed_ms() >= first_lap_ms);
    track.mask = 0x18; tick(50); track.mask = 0xFF; tick(30);
    assert(app_car_get_mode()==CAR_MODE_TRACK);assert(app_car_get_lap_count()==1);
    /* 冷却结束并离开停止线后，再次过线完成第 2 圈刹停 */
    track.mask = 0x18; tick(1100);
    track.mask = 0xFF; tick(20);
    assert(app_car_get_mode()==CAR_MODE_BRAKING);
    assert(app_car_get_stop_reason()==6);
    assert(app_car_get_lap_count()==2);
    assert(app_car_get_track_elapsed_ms() >= 1300);
    assert(app_car_get_last_lap_ms() >= 1180 && app_car_get_last_lap_ms() < app_car_get_track_elapsed_ms());
    tick(350);assert(app_car_get_mode()==CAR_MODE_IDLE);

    /* 场景 3：设为 0 圈（不限圈）时忽略停止线；中途切入遥控冻结计时；RESET,PARAM 恢复默认 1 圈 */
    command("TRK,LAPS,0\n");assert(strstr(tx,"OK,TRK"));
    track.mask = 0x18; command("MODE,2\n"); tick(100);
    track.mask = 0xFF; tick(200);
    assert(app_car_get_mode()==CAR_MODE_TRACK);assert(app_car_get_lap_count()==0);
    command("50,0\n");
    assert(app_car_get_mode()==CAR_MODE_REMOTE);
    uint32_t frozen_ms = app_car_get_track_elapsed_ms();
    assert(frozen_ms >= 295 && frozen_ms <= 310);
    tick(200);assert(app_car_get_track_elapsed_ms() == frozen_ms);
    stopped();
    command("RESET,PARAM\n");assert(app_param_get()->track_laps==1);

    /* 场景 4：中缝直行 (000[]000) 不误判丢线、不画龙；前排 CH0/CH7 靠前过停止线 (0x81 -> 0x00 -> 0x7E) 正常计圈 */
    track.ready = true; track.lost = true; track.mask = 0x00; track.error = 0;
    command("MODE,2\n"); assert(app_car_get_mode()==CAR_MODE_TRACK);
    tick(800);
    assert(app_car_get_mode()==CAR_MODE_TRACK);
    assert(!app_car_is_track_lost());
    assert(app_control_get_state()->steer_pct == 0);
    /* 轻擦 CH3 (-18) 后回到中缝 (0x00)：应轻柔修正且迅速回正，持续 800ms 不丢线停车 */
    track.lost = false; track.mask = 0x08; track.error = -18; tick(20);
    assert(app_control_get_state()->steer_pct < 0 && app_control_get_state()->steer_pct >= -15);
    track.lost = true; track.mask = 0x00; track.error = 0; tick(100);
    assert(app_control_get_state()->steer_pct == 0);
    tick(700);
    assert(app_car_get_mode()==CAR_MODE_TRACK);
    assert(!app_car_is_track_lost());
    /* 急弯前排 CH0 (-100) 过渡到后排 CH1 (-72) 期间短时全白：应保持左打舵且不误停 */
    track.lost = false; track.mask = 0x01; track.error = -100; tick(20);
    track.lost = true; track.mask = 0x00; track.error = 0; tick(100);
    assert(app_car_get_mode()==CAR_MODE_TRACK);
    assert(app_car_is_track_lost());
    assert(app_control_get_state()->steer_pct < -50);
    track.lost = false; track.mask = 0x02; track.error = -72; tick(20);
    assert(!app_car_is_track_lost());
    /* 模拟前排 CH0/CH7 先过停止线离开 (0x81 -> 0x00)，随后后排 6 路压线 (0x7E 持续 10ms) 正常完赛刹停 */
    track.lost = false; track.mask = 0x81; track.error = 0; tick(15);
    track.lost = true; track.mask = 0x00; track.error = 0; tick(15);
    assert(app_car_get_mode()==CAR_MODE_TRACK);
    track.lost = false; track.mask = 0x7E; track.error = 0; tick(10);
    assert(app_car_get_mode()==CAR_MODE_BRAKING);
    assert(app_car_get_stop_reason()==6);
    assert(app_car_get_lap_count()==1);
    tick(350); assert(app_car_get_mode()==CAR_MODE_IDLE);

    /* 场景 5：真正外侧丢线 (CH7 +100 -> 0x00 超过 500ms) 仍可靠触发丢线刹停 (reason=4) */
    p->steer_kp = 0.65f; p->steer_kd = 0.67f; p->track_speed_mms = 700;
    track.lost = false; track.mask = 0x80; track.error = 100;
    command("MODE,2\n"); tick(20);
    /* 低 Kp=0.65 高速 700mm/s 下满舵急弯仍满额触发弯道降速与内轮轻反转 */
    assert(app_control_get_state()->target_vl_mms > 700);
    assert(app_control_get_state()->target_vr_mms <= -150);
    track.lost = true; track.mask = 0x00; track.error = 0; tick(550);
    assert(app_car_get_mode()==CAR_MODE_BRAKING);
    assert(app_car_get_stop_reason()==4);
    tick(350); assert(app_car_get_mode()==CAR_MODE_IDLE);
    /* 遥控满舵保持纯几何阿克曼，不反转内轮 */
    command("60,45\n"); tick(10);
    assert(app_control_get_state()->target_vl_mms > app_control_get_state()->target_vr_mms);
    assert(app_control_get_state()->target_vr_mms > 0);
    stopped();

    /* 场景 6：连续 S 弯 (左急弯 CH0 -> 短暂中缝 -> 右弯 CH5)：验证换向零拖尾与出弯快降慢升防冲车 */
    track.lost = false; track.mask = 0x01; track.error = -100;
    command("MODE,2\n"); tick(40);
    assert(app_control_get_state()->steer_pct <= -60);
    /* 刚出左弯过中缝 20ms，速度应平滑爬升而非瞬间弹回 700mm/s */
    track.lost = false; track.mask = 0x18; track.error = 0; tick(20);
    int16_t mid_v = (int16_t)((app_control_get_state()->target_vl_mms + app_control_get_state()->target_vr_mms) / 2);
    assert(mid_v > 360 && mid_v < 450);
    /* 紧接右弯 CH5 (+45) 首拍即无滞后翻正右打舵 */
    track.lost = false; track.mask = 0x20; track.error = 45; tick(10);
    assert(app_control_get_state()->steer_pct >= 20);
    /* 出第二弯经 CH4 (+18) 回到中缝 (0x00) 瞬间，微分反打应被限幅在 ±6% 内，不把车头反踢过线 */
    track.lost = false; track.mask = 0x10; track.error = 18; tick(10);
    track.lost = true; track.mask = 0x00; track.error = 0; tick(10);
    assert(app_control_get_state()->steer_pct >= -6 && app_control_get_state()->steer_pct <= 6);
    stopped();

    puts("PASS: estop latch, explicit arm, stale frames, HB/PING timeout, stationary guards, calibration exclusion, reset preservation, servo validation, Flash save, physical key recovery, stop-line & lap counting, center-gap & outer-lost tracking, S-curve fast convergence");
}
