/**
 * @file    Buzzer.h
 * @brief   无源蜂鸣器非阻塞分级音效模块（PB4 / TIM3_CH1，1 kHz TIM6 节拍驱动）
 *
 * 硬件时基（与 Core/Src/tim.c 保持一致）：
 *   - APB1 定时器时钟 170 MHz，TIM3 Prescaler = 170 - 1 → 计数频率 1 MHz（1 µs / tick）
 *   - AutoReloadPreload = ENABLE，切换频率写入 ARR / CCR1 无毛刺
 *   - 音量通过 PWM 占空比控制（1~50%，50% 为最大音量）：
 *       * 日常提示音跟随 buzzer_vol_pct（台架默认 10% 柔和不刺耳）
 *       * 保护/高危告警自动提升至各自最低告警音量（20%~50%），无需手动调大台架音量
 *       * buzzer_en = 0 可一键静音全部声音（含高危告警）
 *
 * 四级状态音效总览（全部位于贴片蜂鸣器高灵敏度 1.5~4.4 kHz 频段）：
 *   [一级·致命锁死，优先级 4，周期循环复报]
 *     - 电容短路      (BUZZ_CAP_SHORT, fault=2)       ：4200↔2600 Hz 无缝双音警笛（50%，2.5 s 复报）
 *     - 电容组断连    (BUZZ_CAP_DISC,  fault=6)       ：3800×3 短 + 2200 长（50%，2.5 s 复报）
 *     - 硬件故障锁死  (BUZZ_HW_LOCK,   fault=1 锁死)  ：4000 Hz 三声长高音（50%，2.5 s 复报）
 *     - 未注册/零点错 (BUZZ_UID_LOCK,  fault=7)       ：1600 Hz 低沉三平音（30%，5.0 s 复报）
 *   [二级·可恢复保护，优先级 3，自动提音量单次播报]
 *     - 输入母线过压  (BUZZ_VIN_OV,    fault=5)       ：2200→3200→4400 Hz 两连上冲尖啸（45%）
 *     - 硬件故障重试  (BUZZ_HW_WARN,   fault=1 等待)  ：4000 Hz 两声长高音（40%）
 *     - 输入欠压/断电 (BUZZ_VIN_UV,    fault=4)       ：3300→2400→1500 Hz 三阶梯掉电音（30%）
 *     - 电容低压禁启  (BUZZ_DENY,      fault=3)       ：2400→1600 Hz 低沉双音（25%）
 *   [三级·值得注意的运行提醒，优先级 2，边沿 + 迟滞防刷屏]
 *     - CAN 断联      (BUZZ_CAN_LOST,  online 1→0)    ：3200→2000→3200 Hz 高低高三短音（30%）
 *     - 缓冲能量告急  (BUZZ_BUF_LOW,   Z < 15 J)      ：3600 Hz 极速双短音（30%，>25 J 重武装）
 *     - 电容低电量    (BUZZ_LOW_SOC,   SOC < 15%)     ：2900 Hz 慢速双滴（25%，>25% 重武装）
 *     - 故障自动恢复  (BUZZ_RECOVER,   故障→SYS_RUN)  ：2800→4000 Hz 轻快双升音（20%）
 *   [四级·日常提示音，优先级 1，跟随 buzzer_vol_pct]
 *     - 上电完成      (BUZZ_BOOT)                     ：2616→3296→3920 Hz 上升三音
 *     - 切入充/放电   (BUZZ_CHARGE / BUZZ_DISCHARGE)  ：受 buzzer_pwr_tone_en 独立控制（实车默认关闭）
 */
#ifndef __BUZZER_H__
#define __BUZZER_H__

#include "main.h"

/* ---------------- 蜂鸣器基础参数 ---------------- */
#define BUZZER_TIM_CLK_HZ           1000000U  /* TIM3 计数时钟 1 MHz（170 MHz / 170） */
#define BUZZER_VOL_PCT_DEFAULT      10U       /* 日常提示音默认音量占空比（1~50%；告警音会自动抬高） */
#define BUZZER_PWR_TONE_EN_DEFAULT  0U        /* 充/放电切换音默认关闭（防实车频繁切换吵闹；台架可在线置 1） */

/* ---------------- 锁死故障循环复报间隔（播完静音时长，ms） ---------------- */
#define BUZZER_LOCK_REPEAT_MS       2500U     /* 致命锁死（fault 1锁死 / 2短路 / 6断连）每 2.5 s 复报 */
#define BUZZER_UID_REPEAT_MS        5000U     /* 未注册 UID / 传感器零点异常（fault 7）每 5.0 s 复报 */

/* ---------------- 运行提醒阈值与迟滞 ---------------- */
#define BUZZER_LOW_SOC_ON_PCT       15.0f     /* 电容 SOC 低于 15% 触发低电量提醒 */
#define BUZZER_LOW_SOC_OFF_PCT      25.0f     /* 充回 25% 以上重新武装 */
#define BUZZER_LOW_SOC_DEBOUNCE_MS  200U      /* 低电量连续判定消抖时长 (ms) */

#define BUZZER_BUF_LOW_ON_J         15.0f     /* 裁判缓冲能量 Z 低于 15 J 触发告急提醒 */
#define BUZZER_BUF_LOW_OFF_J        25.0f     /* 回升到 25 J 以上重新武装 */
#define BUZZER_BUF_DEBOUNCE_MS      50U       /* 缓冲能量告急消抖时长 (ms) */

/* ---------------- 充/放电状态判定迟滞与消抖 ---------------- */
#define BUZZER_I_CHG_ON             0.5f      /* I_CAP > +0.5 A 判定为充电态 */
#define BUZZER_I_DIS_ON            -0.5f      /* I_CAP < -0.5 A 判定为放电态 */
#define BUZZER_I_IDLE_TH            0.2f      /* |I_CAP| < 0.2 A 回退为待机态 */
#define BUZZER_STATE_DEBOUNCE_MS    200U      /* 进入充电/放电态消抖时长 (ms) */
#define BUZZER_IDLE_DEBOUNCE_MS     500U      /* 退回待机态消抖时长 (ms) */

/* 预设音效编号（亦可在调试器中直接写入 buzzer_test_tone 试听对应音效） */
typedef enum {
    BUZZ_NONE       = 0U,
    /* 四级：日常提示音 */
    BUZZ_BOOT       = 1U,   /* 上电完成 */
    BUZZ_CHARGE     = 2U,   /* 进入充电状态 */
    BUZZ_DISCHARGE  = 3U,   /* 进入放电状态 */
    /* 三级：运行提醒 */
    BUZZ_RECOVER    = 4U,   /* 故障自动恢复重进闭环 */
    BUZZ_LOW_SOC    = 5U,   /* 电容低电量预警（SOC < 15%） */
    BUZZ_BUF_LOW    = 6U,   /* 裁判缓冲能量告急（Z < 15 J） */
    BUZZ_CAN_LOST   = 7U,   /* CAN 断联（online 1 → 0） */
    /* 二级：可恢复保护 */
    BUZZ_DENY       = 8U,   /* 电容电压过低禁启（pwm_fault == 3） */
    BUZZ_VIN_UV     = 9U,   /* 输入母线欠压 / 裁判断电（pwm_fault == 4） */
    BUZZ_HW_WARN    = 10U,  /* 硬件故障瞬时重试（pwm_fault == 1 等待） */
    BUZZ_VIN_OV     = 11U,  /* 输入母线过压（pwm_fault == 5） */
    /* 一级：致命锁死 */
    BUZZ_UID_LOCK   = 12U,  /* 未注册 UID / 零点异常（pwm_fault == 7） */
    BUZZ_HW_LOCK    = 13U,  /* 硬件故障超次锁死（pwm_fault == 1 锁死） */
    BUZZ_CAP_DISC   = 14U,  /* 电容组断连锁死（pwm_fault == 6） */
    BUZZ_CAP_SHORT  = 15U,  /* 电容侧短路锁死（pwm_fault == 2） */
    BUZZ_TONE_COUNT = 16U
} Buzzer_Tone_t;

/* 蜂鸣器监测到的功率流向状态 */
typedef enum {
    BUZZ_PWR_IDLE      = 0U,
    BUZZ_PWR_CHARGE    = 1U,
    BUZZ_PWR_DISCHARGE = 2U
} Buzzer_PwrState_t;

/* 调试器在线可控/可观测变量 */
extern volatile uint8_t           buzzer_en;          /* 1 = 使能发声；0 = 全部静音（含高危告警） */
extern volatile uint8_t           buzzer_vol_pct;     /* 日常音音量占空比 1~50%（告警音会自动抬高到各自下限） */
extern volatile uint8_t           buzzer_pwr_tone_en; /* 1 = 播报充/放电切换音；0 = 关闭（默认关闭） */
extern volatile uint8_t           buzzer_test_tone;   /* 调试试听：写入 1~15 立刻试播该音效并自动清零 */
extern volatile Buzzer_PwrState_t buzzer_pwr_state;   /* 当前识别到的待机 / 充电 / 放电态 */

void Buzzer_Init(void);
void Buzzer_Play(Buzzer_Tone_t tone);
void Buzzer_Stop(void);
void Buzzer_Tick_1ms(void);

#endif
