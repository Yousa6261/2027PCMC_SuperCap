/**
 * @file    Power_Limit.h
 * @brief   第 3/4 步：输入功率 / 输入电流限制环（双向 PI：充电 + 放电补能）
 *          输出 = 电容侧电流上限 (A)：> 0 允许充电，< 0 要求电容放电向母线补能
 *          与 Cap_Protect 充电限流取小后交给电压环做上限
 */
#ifndef __POWER_LIMIT_H__
#define __POWER_LIMIT_H__

#include "main.h"

/* ---------------- 功率环给定与 PI 增益 ---------------- */
#define PWR_P_SET_DEFAULT     45.0f    /* 默认输入功率上限 (W)；第 5 步改由裁判系统 / CAN 下发 */
#define PWR_I_IN_MAX_DEFAULT  5.0f     /* 默认输入电流上限 (A) */
#define PWR_KP_DEFAULT        0.25f    /* 比例增益 (A/A)：突载首拍 (14.7 µs) 立即输出补能，相对稳定临界 (~4.9) 留足裕度 */
#define PWR_KI_DEFAULT        0.005f  /* 积分增益 (A/A·拍)：68 kHz 下 τ ≈ 5.6 ms，稳态零静差 */
#define PWR_TRACK_MARGIN_A    0.5f     /* 防饱和：浮充时功率环输出最多领先电压环指令 0.5 A（电容侧） */
#define PWR_I_CAP_MAX         12.0f    /* 功率环输出硬上限 (A) */

/* ---------------- 输入母线电压保护（V_IN） ---------------- */
#define PWR_VIN_DROOP_HI      18.5f    /* 充电欠压降额起点：低于此值线性收小充电功率上限 P_lim */
#define PWR_VIN_DROOP_LO      16.0f    /* 充电欠压降额终点：低于 UVLO 16.5 V，断电经过 16.5 V 时仍有正负载拉低母线 */
#define PWR_VIN_DIS_UV_HI     17.8f    /* 放电欠压降额起点：17.8 V 以上保留 100% 放电救母线能力（6S 实车最低 23.2 V） */
#define PWR_VIN_DIS_UV_LO     16.8f    /* 放电欠压降额终点：先于 16.5 V UVLO 归零，杜绝断电瞬间向母线倒灌 */
#define PWR_VIN_OVP_LO        27.0f    /* 过压降额起点：高于此值放电电流上限开始线性收小（为动能回收留余量） */
#define PWR_VIN_OVP_HI        28.0f    /* 过压降额终点：放电上限归零，当拍截断反向放电（低于软件停波 28.5 V） */

typedef struct {
    float   p_set;      /* 给定输入功率上限 (W)，调试器 / CAN 可改 */
    float   i_in_max;   /* 给定输入电流上限 (A)，调试器可改 */
    float   kp;         /* 比例增益 (A/A)，调试器可在线调 */
    float   ki;         /* 积分增益 (A/A·拍)，调试器可在线调 */
    float   p_in;       /* 观测：实测总输入功率（底盘 + 超电）(W) */
    float   p_lim;      /* 观测：实际生效的功率上限（含电流限、充电欠压降额）(W) */
    float   i_int;      /* 观测：内部积分状态 (A)（与比例项分离，避免抗饱和误卷入比例项） */
    float   i_cap_lim;  /* 输出：电容侧电流上限 (A)，> 0 充电、< 0 放电补能 */
    float   i_dis_lim;  /* 观测：当前允许的最大放电电流 (A，正数)，含电容低电量与母线过/欠压降额 */
    uint8_t dis_en;     /* 1 = 允许放电补能；0 = 仅充电（与第 3 步行为完全一致，默认） */
} PwrLim_t;

extern volatile PwrLim_t pwr_lim;

void  PwrLim_Reset(void);
float PwrLim_Update(float vin, float ibat, float vcap, float i_cap_track, float i_dis_max);

#endif