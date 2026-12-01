/**
 * @file    Pwr_Est.h
 * @brief   功率估算与标定模块（1 kHz，在 TIM6 回调中调用，不进入 68 kHz 控制中断）
 *
 * 功能：
 *   1. 变换器损耗补偿：P_Chassis = (P_In − P_Cap) − P_loss，贴近电机真实功率
 *        P_loss = p_board_w + (发波时) a0 + a1·|I_L| + a2·I_L²，系数见 Board_Config 的 LossModel_t
 *        I_L 在 ±0.5 A 之间对充/放电两组系数线性过渡，避免切换时补偿值跳变
 *   2. 母线侧可用放电功率 P_avail：考虑满电流时的 ESR 压降与放电损耗
 *   3. 母线侧可用能量 E = ½·C_est·(V_OCV² − V_cut²) × η_dis
 *   4. 容量 C（库仑计数）与 ESR（电流阶跃）在线辨识：只用于 2、3 的估算，不参与保护与控制
 *   5. 标定辅助 pwr_cal：每 0.5 s 输出一组窗口平均值，调试器低速采样也不受纹波影响
 *
 * 在线可调：pwr_est.loss 是 board_cfg->loss 的 RAM 副本，调试器改了立即生效（掉电恢复为配置值）。
 */
#ifndef __PWR_EST_H__
#define __PWR_EST_H__

#include "main.h"
#include "Board_Config.h"

/* ---------------- 估算参数 ---------------- */
#define PWR_EST_ETA_DEFAULT   0.95f    /* 未标定时的放电效率 */
#define PWR_EST_ETA_MIN       0.80f
#define PWR_EST_ETA_MAX       0.99f
#define PWR_LOSS_BLEND_A      0.5f     /* 充/放电系数过渡区半宽 (A) */

/* ---------------- 标定窗口 ---------------- */
#define PWR_CAL_WIN_MS        500U     /* 窗口长度 0.5 s */

/* ---------------- 容量 C 辨识（库仑计数） ---------------- */
#define PWR_C_QUIET_I         0.5f     /* 静点判据：|I_CAP| < 0.5 A */
#define PWR_C_QUIET_MS        50U      /*          持续 50 ms */
#define PWR_C_MIN_DV          1.5f     /* 两个静点间 |ΔV_OCV| ≥ 1.5 V 才计算 */
#define PWR_C_MAX_MS          20000U   /* 两个静点间不超过 20 s（限制电流零偏的积分误差） */
#define PWR_C_ALPHA           0.2f     /* 指数平滑系数 */
#define PWR_C_LIM_LO          0.6f     /* 限幅：c_nom × [0.6, 1.4] */
#define PWR_C_LIM_HI          1.4f

/* ---------------- ESR 辨识（电流阶跃） ---------------- */
#define PWR_ESR_DI_MIN        3.0f     /* 2 ms 内 |ΔI_CAP| ≥ 3 A 才计算 */
#define PWR_ESR_HOLD_MS       5U       /* 命中一次后 5 ms 内不重复计算同一个阶跃 */
#define PWR_ESR_ALPHA         0.05f
#define PWR_ESR_REJ_LO        0.25f    /* 单次样本超出 esr_ohm × [0.25, 5] 视为异常丢弃 */
#define PWR_ESR_REJ_HI        5.0f
#define PWR_ESR_LIM_LO        0.5f     /* 平滑结果限幅：esr_ohm × [0.5, 3] */
#define PWR_ESR_LIM_HI        3.0f

typedef struct {
    /* ---- 在线可调：损耗系数副本 ---- */
    LossModel_t loss;
    /* ---- 输出 ---- */
    float    p_loss_w;       /* 当前损耗估计 (W) */
    float    p_chassis_w;    /* 补偿后的底盘功率，1 ms 瞬时值 (W)（CAN 回传用周期平均） */
    float    p_avail_w;      /* 母线侧可用放电功率 (W)；停波 / 故障 / 只充电时为 0 */
    float    e_avail_j;      /* 母线侧可用能量 (J) */
    float    eta_dis;        /* 放电效率估计 */
    /* ---- 在线辨识 ---- */
    float    c_est_f;        /* 容量估计 (F) */
    float    esr_est_ohm;    /* ESR 估计 (Ω) */
    uint16_t c_upd_cnt;      /* C 已更新次数 */
    uint16_t esr_upd_cnt;    /* ESR 已更新次数 */
    float    c_last_raw_f;   /* 最近一次 C 原始计算值（未平滑，调试用） */
    float    esr_last_raw;   /* 最近一次 ESR 原始计算值（未平滑，调试用） */
} PwrEst_t;

typedef struct {
    float    d_avg;          /* mean(P_In − P_Cap) (W) */
    float    p_in_avg;       /* mean(P_In) (W) */
    float    p_cap_avg;      /* mean(P_Cap) (W) */
    float    il_avg;         /* mean(I_L) (A) */
    float    il_abs_avg;     /* mean(|I_L|) (A) */
    float    il2_avg;        /* mean(I_L²) (A²) */
    float    vin_avg;        /* mean(V_IN) (V) */
    float    vcap_avg;       /* mean(V_CAP) (V) */
    float    ibat_avg;       /* mean(I_BAT) (A) */
    float    bb_frac;        /* 窗口内处于 BB / Boost 的比例 0~1 */
    float    run_frac;       /* 窗口内发波的比例 0~1 */
    float    il_pos_frac;    /* 窗口内 I_L > 0 的比例 0~1（拟合时用于剔除变号窗口） */
    uint32_t seq;            /* 窗口序号，每刷新一次 +1（最后写入） */
} PwrCal_t;

extern volatile PwrEst_t pwr_est;
extern volatile PwrCal_t pwr_cal;

void  PwrEst_Init(void);           /* 必须在 BoardCfg_Init() 之后调用 */
void  PwrEst_Tick_1ms(void);       /* TIM6 1 kHz：放在 CanComm_Tick_1ms() 之前 */
float PwrEst_TakeLossAvg(void);    /* 取出并清零上次调用以来的平均损耗 (W)（CAN 每帧调用一次） */

#endif
