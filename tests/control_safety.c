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
    puts("PASS: estop latch, explicit arm, stale frames, HB/PING timeout, stationary guards, calibration exclusion, reset preservation, servo validation, Flash save, physical key recovery");
}
