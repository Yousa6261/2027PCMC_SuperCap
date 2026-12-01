/**
 * @file    Cap_Protect.h
 * @brief   超级电容组保护层（第 2/5 步）：
 *            - 基于 Board_Config 自动适配 9S60F / 7S3P25F 参数
 *            - 内阻补偿开路电压 V_OCV 与低电量线性降额
 *            - 电容侧软件短路保护（68 kHz）与电容组断连检测（1 kHz）
 */
#ifndef __CAP_PROTECT_H__
#define __CAP_PROTECT_H__

#include "main.h"

/* ---------------- 通用固定保护参数（其余随电容组变化的参数已迁至 Board_Config） ---------------- */
#define CAP_I_TRICKLE      1.0f    /* 深度亏电（< 5 V）时的涓流充电电流 (A) */

#define CAP_SCP_V          4.0f    /* 软件短路判据：V_CAP ≤ 4.0 V */
#define CAP_SCP_I          6.0f    /*              且 I_CAP ≥ 6.0 A */
#define CAP_SCP_CNT        8U      /*              连续命中 8 拍（约 118 µs） */

/* ---------------- 电容组断连检测参数（1 kHz TIM6 判定） ---------------- */
#define CAP_DISC_WIN_MS    5U      /* 滑动窗口长度 (ms) */
#define CAP_DISC_DV_TH     2.5f    /* 5 ms 内 |ΔV_OCV| > 2.5 V（真实 6.67 F 需 > 3300 A，零误报） */
#define CAP_DISC_DQ_MAX    0.25f   /* 且窗口内累计电荷 |ΔQ| < 0.25 C（对应等效容值 < 0.1 F） */
#define CAP_DISC_DROP_HI   8.0f    /* 放电骤塌检测：20 ms 内曾高于 8 V */
#define CAP_DISC_DROP_LO   3.0f    /* 且放电期间骤跌至 < 3 V 判为断连 */

typedef struct {
    float   v_ocv;       /* 扣除内阻压降后的电容开路电压估计值 (V) */
    float   i_chg_max;   /* 当前允许的电容侧最大充电电流 (A) */
    float   i_dis_max;   /* 当前允许的电容侧最大放电电流 (A) */
    uint8_t scp_cnt;     /* 软件短路连续计数 */
} Cap_State_t;

extern volatile Cap_State_t cap_st;        /* 电容保护实时状态 */
extern volatile uint8_t     cap_guard_en;  /* 1 = 接真电容组（启用 3 V 启波与断连保护）；0 = 纯电子负载台架测试 */

float   Cap_GetOCV(float vcap, float icap);
void    Cap_UpdateLimit(float vcap, float icap);
uint8_t Cap_CheckShort(float vcap, float icap);
uint8_t Cap_StartAllowed(float vcap);
void    Cap_ResetDisconnect(float v_ocv_init);
uint8_t Cap_CheckDisconnect_1ms(float vcap, float icap, float out_cmd);

#endif