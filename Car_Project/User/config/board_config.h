/**
 * @file    board_config.h
 * @brief   STM32G071 智能小车硬件与默认参数集中配置文件
 */

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "main.h"

/*===========================================================================
 * 1. 电机驱动配置 - CP2119LDTR(XBLW) 慢衰减（电子刹车调速）
 *    左电机: TIM1 CH1 (PA8 FI_L) / CH2 (PA9 BI_L)
 *    右电机: TIM1 CH3 (PA10 FI_R) / CH4 (PA11 BI_R)
 *    TIM1 ARR = 3199 -> 20 kHz, 满占空比 CCR = 3200
 *===========================================================================*/
#define MOTOR_PWM_PERIOD                3200U
#define MOTOR_PWM_MAX                   3200
#define MOTOR_DEADZONE                  100

/* 左右电机镜像对称安装：右侧方向符号取 -1，使双轮 +PWM 均为车体前进方向 */
#define MOTOR_LEFT_DIR_SIGN             (1)
#define MOTOR_RIGHT_DIR_SIGN            (-1)

/* 停止过渡保护：先电子刹车停稳，再释放自由滑行 */
#define MOTOR_BRAKE_STOP_MS             300U
/* 遥控模式下持续 0 速超过该时间自动转自由滑行（ms） */
#define MOTOR_REMOTE_IDLE_COAST_MS      1500U
/* 遥控模式下通信失联看门狗超时：超过该时间未收到新遥控指令自动刹停（ms） */
#define MOTOR_REMOTE_TIMEOUT_MS         1000U

/*===========================================================================
 * 2. 编码器与轮系参数 - MD310Z20_7.4V
 *    左轮: TIM2 (32-bit, PA15 A_L / PB3 B_L)
 *    右轮: TIM3 (16-bit, PB4  A_R / PB5 B_R)
 *    13 线 * 4 倍频 * 1:20 减速比 = 1040 脉冲/轮圈
 *    轮径 54 mm -> 周长 169.646 mm, 最高理论线速度约 1272 mm/s
 *===========================================================================*/
#define ENCODER_PPR_BASE                13U
#define ENCODER_QUAD_MULT               4U
#define ENCODER_GEAR_RATIO              20U
#define ENCODER_COUNTS_PER_REV          (ENCODER_PPR_BASE * ENCODER_QUAD_MULT * ENCODER_GEAR_RATIO)
#define WHEEL_DIAMETER_MM               54.0f
#define WHEEL_CIRCUMFERENCE_MM          (3.1415926f * WHEEL_DIAMETER_MM)

/* 与 MOTOR_RIGHT_DIR_SIGN=-1 成对匹配：双轮车体前进时测速均为正，保持速度闭环负反馈 */
#define ENCODER_LEFT_SIGN               (1)
#define ENCODER_RIGHT_SIGN              (-1)

/*===========================================================================
 * 3. 8 路循迹配置 - ADS7830IPWR (I2C1 PB8/PB9) + SI2302A NMOS (PB12)
 *    DP-IRP8307 射极 47k 下拉: 反射强(白面)电压高, 反射弱(黑线)电压低
 *===========================================================================*/
#define ADS7830_I2C_ADDR                0x4BU
#define ADS7830_I2C_TIMEOUT_MS          10U
#define ADS7830_DEFAULT_POWER_MODE      ADS7830_INTERNAL_REF_OFF_ADC_ON
/* 主板 U14(Pin3=SCL/PB8, Pin4=SDA/PB9) 与循迹板 U3(Pin3=SDA, Pin4=SCL) 交叉：
 * 设为 1 时软件对调为 PB9=SCL, PB8=SDA；若日后挑线/改板修正，改 0 切回硬件 I2C1 */
#define ADS7830_SWAP_SCL_SDA            1U

#define TRACK_SENSOR_NUM                8U
#define TRACK_WEIGHT_LIST               { -100, -75, -50, -25, 25, 50, 75, 100 }
#define TRACK_DEFAULT_THRESHOLD         100U
#define TRACK_DEFAULT_BLACK_IS_HIGH     0U      /* 0: raw < th 为黑线; 1: raw > th 为黑线 */
#define TRACK_DEFAULT_DIFF_MODE         1U      /* 1: 差分消环境光(lit - ambient); 0: 直采 */
#define TRACK_LOST_MAX_COUNT            50U     /* 50 * 10ms = 500ms 连续丢线停车 */
#define TRACK_FAIL_SKIP_TICKS           50U     /* I2C 异常退避 50ms，避免阻塞主循环 */

/* MOS (PB12): SI2302A NMOS 高电平开启红外发射管 */
#define MOS_ACTIVE_LEVEL                GPIO_PIN_SET
#define MOS_INACTIVE_LEVEL              GPIO_PIN_RESET

/*===========================================================================
 * 4. 电池电压检测 - ADC1_IN10 (PB2), R19=68k / R20=15k, 3S 锂电池
 *===========================================================================*/
#define BAT_VREF_MV                     3300U
#define BAT_ADC_MAX                     4095U
#define BAT_DIV_R_TOP_K                 68U
#define BAT_DIV_R_BOT_K                 15U
#define BAT_FILTER_DEPTH                8U

/* 3S LiPo 电量估算与滞回低压告警阈值 (mV) */
#define BAT_FULL_MV                     12600U
#define BAT_EMPTY_MV                    9900U
#define BAT_LOW_ON_MV                   10500U  /* 低于 10.5V 触发低压告警 */
#define BAT_LOW_OFF_MV                  10800U  /* 高于 10.8V 解除低压告警 */

/*===========================================================================
 * 5. USART3 通信与参数 Flash 存储配置
 *===========================================================================*/
#define UART_LINK_RX_BUF_SIZE           256U    /* 必须为 2 的幂 */
#define UART_LINK_TX_BUF_SIZE           512U    /* 必须为 2 的幂 */
#define UART_LINK_LINE_MAX              96U
#define UART_LINK_LEGACY_IDLE_MS        5U      /* 无换行单字节指令防启动日志误触发窗口 */

/* STM32G071CBU6 128 KB Flash 最后一页 (Page 63, 2 KB) */
#define FLASH_PARAM_PAGE                63U
#define FLASH_PARAM_ADDR                0x0801F800UL
#define FLASH_PARAM_MAGIC               0x43415231UL /* "CAR1" */
#define FLASH_PARAM_VERSION             3U

/* 舵机配置 - PB1 (TIM14_CH1, 50Hz, 1us 分辨率，默认保守限位防初次上电顶死) */
#define SERVO_PULSE_MIN_US              500U
#define SERVO_PULSE_MAX_US              2500U
#define SERVO_DEFAULT_LEFT_US           1900U   /* 默认左限位 (-100%, 脉宽大为左) */
#define SERVO_DEFAULT_CENTER_US         1500U   /* 默认中位 (0%) */
#define SERVO_DEFAULT_RIGHT_US          1100U   /* 默认右限位 (+100%, 脉宽小为右) */

/* 阿克曼转向几何参数（前轮舵机转向 + 后双轮电子差速） */
#define ACKERMANN_WHEELBASE_MM          125.0f  /* 轴距 L = 125.0 mm */
#define ACKERMANN_TRACK_WIDTH_MM        125.6f  /* 后轮距 W = 125.6 mm */
#define ACKERMANN_MAX_STEER_DEG         40.0f   /* 左右限位对应最大前轮转角 40° */
#define ACKERMANN_DEG2RAD               0.0174532925f

/* 红外自动校准参数 */
#define TRACK_ENV_CAL_SETTLE_MS         20U     /* 关灯后等待光敏管放电稳定 (ms) */
#define TRACK_ENV_CAL_SAMPLES           16U     /* 每路环境光均值采样次数 */
#define TRACK_TH_CAL_DURATION_MS        3000U   /* 一键扫线定阈值持续时长 (ms) */
#define TRACK_TH_CAL_MIN_CONTRAST       18U     /* 有效黑白最小对比度阈值 */

/*===========================================================================
 * 6. 非阻塞调度周期配置 (ms)
 *===========================================================================*/
#define TASK_TRACK_PERIOD_MS            1U      /* 差分模式 10 步 = 10ms (100Hz) 一帧 */
#define TASK_CONTROL_PERIOD_MS          10U     /* 双轮独立速度 PID + 巡线 PD (100Hz) */
#define TASK_KEY_PERIOD_MS              10U     /* 按键消抖扫描 */
#define TASK_BATTERY_PERIOD_MS          100U    /* 电池电压采样滤波 */
#define TASK_LED_PERIOD_MS              100U    /* LED 状态指示 */
#define TELEMETRY_DEFAULT_PERIOD_MS     100U    /* 默认遥测上报周期 (10Hz) */
#define TELEMETRY_MIN_PERIOD_MS         20U
#define TELEMETRY_MAX_PERIOD_MS         2000U

/* 按键配置 (PD1~PD3 低电平有效) */
#define KEY_ACTIVE_LEVEL                GPIO_PIN_RESET
#define KEY_DEBOUNCE_TICKS              3U      /* 3 * 10ms = 30ms */
#define KEY_LONG_PRESS_TICKS            80U     /* 80 * 10ms = 800ms */

/*===========================================================================
 * 7. 默认控制与 PID 参数 (单位: 速度 mm/s)
 *===========================================================================*/
#define SPEED_LIMIT_MAX_MMS             1100
#define DEFAULT_TRACK_SPEED_MMS         400
#define DEFAULT_REMOTE_MAX_SPEED_MMS    700
#define DEFAULT_REMOTE_TURN_SPEED_MMS   450

/* 左右轮独立速度闭环 PID (输入误差 mm/s -> 输出 PWM [-3200, +3200]) */
#define DEFAULT_PID_VEL_KP              2.80f
#define DEFAULT_PID_VEL_KI              0.60f
#define DEFAULT_PID_VEL_KD              0.05f
#define PID_VEL_INTEGRAL_MAX            4500.0f

/* 阿克曼巡线转向外环 PD (输入误差 [-100, +100] -> 输出舵机打角比例 [-100%, +100%]) */
#define DEFAULT_PID_STEER_KP            0.85f
#define DEFAULT_PID_STEER_KI            0.00f
#define DEFAULT_PID_STEER_KD            0.35f
#define PID_STEER_INTEGRAL_MAX          50.0f
#define PID_STEER_OUTPUT_MAX            100.0f

#endif /* BOARD_CONFIG_H */
