/**
 * @file    Buffer_Loop.h
 * @brief   第 6 步：裁判系统缓冲能量外环（1 kHz，在 TIM6 回调中调用）
 *
 * 裁判规则（地面机器人底盘）：
 *   每 100 ms 结算一次：Z = Z − (Pr − Pl) × 0.1，Z 上限 Q = 60 J；Z ≤ 0 时底盘断电 5 s
 *   Pr = 裁判功率模块测到的底盘输出功率 = 本板输入功率 Sampling.P_In（底盘 + 超电总和）
 *
 * 外环公式：
 *   P_set = Pl − P_margin + Kz × (Z − Z_ref)
 *   先限幅到 [Pl − dp_dn, Pl + dp_up]，再限幅到 CAN 合法范围 [20, 150] W
 *     - Z 高于 Z_ref：输入功率上限略高于 Pl，把多出来的缓冲能量转存进电容
 *     - Z 低于 Z_ref：输入功率上限压到 Pl 以下，回补缓冲能量
 *     - 稳态：Z 停在 Z_ref + P_margin / Kz 附近（默认 40 + 2/0.5 = 44 J），给毫秒级功率尖峰留储备
 *     - 时间常数 1/Kz = 2 s：远慢于 68 kHz 功率环，也远长于裁判 100 ms 结算周期，各环互不干扰
 *   下调立即生效（缓冲能量变少要马上收），上调按 slew_up 限速（默认 100 W/s）
 *
 * 写入规则：
 *   - CAN 在线时，pwr_lim.p_set 只由本模块写入（Can_Comm.c 不再直接写）
 *   - CAN 断联时本模块不写，保持 Can_Comm.c 回落的保底功率（45 W）；重连后从保底值斜坡上升
 *   - 主控标记 Z 无效（或 en = 0）时，P_set = Pl − P_margin，不带 Z 项
 *
 * 所有参数都在 buf_loop 结构体里，调试器可在线修改。
 */
#ifndef __BUFFER_LOOP_H__
#define __BUFFER_LOOP_H__

#include "main.h"

/* ---------------- 外环默认参数 ---------------- */
#define BUF_EN_DEFAULT        1U       /* 1 = 启用缓冲能量外环；0 = P_set = Pl − P_margin */
#define BUF_Z_REF_DEFAULT     40.0f    /* 缓冲能量目标储备 (J)：留给瞬时功率尖峰 */
#define BUF_KZ_DEFAULT        0.5f     /* 外环增益 (W/J)：时间常数 1/Kz = 2 s */
#define BUF_P_MARGIN_DEFAULT  2.0f     /* 测量口径余量 (W)：联调时按裁判读数与本板 P_in 的稳态差值修正 */
#define BUF_DP_UP_DEFAULT     15.0f    /* 最多比 Pl 高多少 (W) */
#define BUF_DP_DN_DEFAULT     15.0f    /* 最多比 Pl 低多少 (W) */
#define BUF_SLEW_UP_DEFAULT   0.1f     /* 上调限速 (W/ms) = 100 W/s */
#define BUF_Z_MAX             300.0f   /* Z 输入限幅 (J)，防异常值；超过 60 J 时公式会被 dp_up 截住 */

typedef struct {
    /* ---- 可在线调的参数 ---- */
    uint8_t en;         /* 1 = 启用外环 */
    float   z_ref;      /* 缓冲能量目标储备 (J) */
    float   kz;         /* 外环增益 (W/J) */
    float   p_margin;   /* 测量口径余量 (W) */
    float   dp_up;      /* 上偏限幅 (W) */
    float   dp_dn;      /* 下偏限幅 (W) */
    float   slew_up;    /* 上调限速 (W/ms) */
    /* ---- 观测量 ---- */
    float   pl;         /* 主控转发的上限功率 Pl (W) */
    float   z;          /* 主控转发的缓冲能量 Z (J)，仅在有效时刷新 */
    float   p_target;   /* 外环计算出的功率上限（限速前）(W) */
    float   p_out;      /* 实际写入 pwr_lim.p_set 的值 (W) */
    uint8_t active;     /* 1 = CAN 在线且 Z 有效，外环正在调节 */
} BufLoop_t;

extern volatile BufLoop_t buf_loop;

void BufLoop_Init(void);
void BufLoop_Tick_1ms(uint8_t online, float pl, float z, uint8_t z_valid);

#endif
