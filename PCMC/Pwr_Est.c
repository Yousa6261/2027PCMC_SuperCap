/**
 * @file    Pwr_Est.c
 * @brief   功率估算与标定模块实现（说明见 Pwr_Est.h）
 *
 * 实时性：全部在 TIM6 (1,0) 中运行，与 68 kHz HRTIM、FDCAN2 同级不抢占，读写共享变量无需关中断。
 *         每拍约 60 次浮点运算，硬件 FPU 下 < 1 µs。
 */
#include "Pwr_Est.h"
#include "Power_Function.h"   /* measure[]、Sampling、pcmc_mode、PCMC_Gain、PCMC_PickMode */
#include "Power_Limit.h"      /* pwr_lim */
#include "Cap_Protect.h"      /* cap_st、cap_guard_en、Cap_GetOCV */
#include "User_Task.h"        /* pwm_enabled、sys_state、I_max、clampf */
#include <math.h>

volatile PwrEst_t pwr_est;
volatile PwrCal_t pwr_cal;

/* CAN 回传周期内的损耗平均 */
static float    loss_acc = 0.0f;
static uint32_t loss_cnt = 0U;

/* 标定窗口累加器 */
static float    cal_d, cal_pin, cal_pcap, cal_il, cal_il_abs, cal_il2, cal_vin, cal_vcap, cal_ibat;
static uint16_t cal_n, cal_bb_n, cal_run_n, cal_pos_n;

/* 容量辨识状态 */
static uint8_t  c_seg_active = 0U;
static float    c_q          = 0.0f;   /* 段内累计电荷 (C) */
static float    c_v0         = 0.0f;   /* 段起点 V_OCV (V) */
static uint32_t c_ms         = 0U;
static uint16_t quiet_ms     = 0U;

/* ESR 辨识状态：最近 3 拍的 I_CAP / V_CAP */
static float    esr_i_hist[3];
static float    esr_v_hist[3];
static uint8_t  esr_idx      = 0U;
static uint8_t  esr_fill     = 0U;
static uint8_t  esr_hold_ms  = 0U;

/* ======================================================================
 *                         1. 损耗模型
 * ====================================================================== */

/**
 * @brief  损耗估计 (W)
 * @param  il      电感平均电流 (A)，充电为正
 * @param  bb      0 = Buck 系数；1 = BB / Boost 系数
 * @param  pwm_on  0 = 停波，只计本板静态自耗
 */
static float Loss_Eval(const LossModel_t *m, float il, LossMode_t mode, uint8_t pwm_on)
{
    float p = m->p_board_w;
    if (!pwm_on) return p;

    const LossCoef_t *cc = &m->c[LOSS_CHG][mode];
    const LossCoef_t *cd = &m->c[LOSS_DIS][mode];
    float a  = fabsf(il);
    float lc = cc->a0 + a * (cc->a1 + a * cc->a2);
    float ld = cd->a0 + a * (cd->a1 + a * cd->a2);

    /* I_L = −0.5 A 及以下全用放电组，+0.5 A 及以上全用充电组，中间线性过渡 */
    float w = clampf((il + PWR_LOSS_BLEND_A) * (0.5f / PWR_LOSS_BLEND_A), 0.0f, 1.0f);
    float l = p + ld + (lc - ld) * w;
    return (l > 0.0f) ? l : 0.0f;
}

/* 只算变换器部分（不含本板静态自耗） */
static float Loss_Conv(const LossModel_t *m, float il, LossMode_t mode)
{
    float l = Loss_Eval(m, il, mode, 1U) - m->p_board_w;
    return (l > 0.0f) ? l : 0.0f;
}

/* ======================================================================
 *                         2. 标定窗口
 * ====================================================================== */
static void Cal_Reset(void)
{
    cal_d = cal_pin = cal_pcap = cal_il = cal_il_abs = cal_il2 = cal_vin = cal_vcap = cal_ibat = 0.0f;
    cal_n = cal_bb_n = cal_run_n = cal_pos_n = 0U;
}

static void Cal_Update(float d, float pin, float pcap, float il, float vin, float vcap, float ibat,
                       uint8_t bb, uint8_t run)
{
    cal_d      += d;
    cal_pin    += pin;
    cal_pcap   += pcap;
    cal_il     += il;
    cal_il_abs += fabsf(il);
    cal_il2    += il * il;
    cal_vin    += vin;
    cal_vcap   += vcap;
    cal_ibat   += ibat;
    if (bb)        cal_bb_n++;
    if (run)       cal_run_n++;
    if (il > 0.0f) cal_pos_n++;

    if (++cal_n >= PWR_CAL_WIN_MS)
    {
        const float k = 1.0f / (float)cal_n;
        pwr_cal.d_avg       = cal_d * k;
        pwr_cal.p_in_avg    = cal_pin * k;
        pwr_cal.p_cap_avg   = cal_pcap * k;
        pwr_cal.il_avg      = cal_il * k;
        pwr_cal.il_abs_avg  = cal_il_abs * k;
        pwr_cal.il2_avg     = cal_il2 * k;
        pwr_cal.vin_avg     = cal_vin * k;
        pwr_cal.vcap_avg    = cal_vcap * k;
        pwr_cal.ibat_avg    = cal_ibat * k;
        pwr_cal.bb_frac     = (float)cal_bb_n * k;
        pwr_cal.run_frac    = (float)cal_run_n * k;
        pwr_cal.il_pos_frac = (float)cal_pos_n * k;
        pwr_cal.seq++;                      /* 最后写序号，上位机以序号变化为准记录一行 */
        Cal_Reset();
    }
}

/* ======================================================================
 *                         3. 容量 C 在线辨识（库仑计数）
 *   静点：|I_CAP| < 0.5 A 持续 50 ms，此时用固定 ESR 算的 V_OCV 误差很小。
 *   静点期间不断把段起点刷新为“当前”；离开静点后累计电荷；
 *   下一次确认静点时，若 |ΔV_OCV| ≥ 1.5 V 且用时 ≤ 20 s，C = ΔQ / ΔV_OCV。
 * ====================================================================== */
static void Ident_Capacitance(float vcap, float icap)
{
    if (!cap_guard_en || vcap < cap_pack->v_start_min)
    {
        c_seg_active = 0U;
        quiet_ms     = 0U;
        return;
    }

    const float v_ocv = Cap_GetOCV(vcap, icap);   /* 用配置里的固定 ESR，与保护层一致 */

    if (fabsf(icap) < PWR_C_QUIET_I)
    {
        if (quiet_ms < 0xFFFFU) quiet_ms++;
    }
    else
    {
        quiet_ms = 0U;
    }

    if (quiet_ms >= PWR_C_QUIET_MS)
    {
        /* 刚确认进入静点：结算上一段 */
        if ((quiet_ms == PWR_C_QUIET_MS) && c_seg_active)
        {
            float dv = v_ocv - c_v0;
            if ((fabsf(dv) >= PWR_C_MIN_DV) && (c_ms <= PWR_C_MAX_MS))
            {
                float c_raw = c_q / dv;
                pwr_est.c_last_raw_f = c_raw;
                if (c_raw > 0.0f)
                {
                    float c_nom = cap_pack->c_nom_f;
                    float c_new = pwr_est.c_est_f + PWR_C_ALPHA * (c_raw - pwr_est.c_est_f);
                    pwr_est.c_est_f = clampf(c_new, c_nom * PWR_C_LIM_LO, c_nom * PWR_C_LIM_HI);
                    if (pwr_est.c_upd_cnt < 0xFFFFU) pwr_est.c_upd_cnt++;
                }
            }
        }
        /* 静点期间段起点跟着刷新 */
        c_seg_active = 1U;
        c_q          = 0.0f;
        c_v0         = v_ocv;
        c_ms         = 0U;
    }
    else if (c_seg_active)
    {
        c_q += icap * 0.001f;
        if (++c_ms > PWR_C_MAX_MS)
        {
            c_seg_active = 0U;   /* 太久没回到静点：放弃本段，等下一个静点重新开始 */
        }
    }
}

/* ======================================================================
 *                         4. ESR 在线辨识（电流阶跃）
 *   V_CAP = V_OCV + I_CAP·ESR，2 ms 内电容本身电压变化可忽略（10 A × 2 ms / 7.8 F ≈ 2.6 mV）
 *   → ESR ≈ ΔV_CAP / ΔI_CAP
 * ====================================================================== */
static void Ident_Esr(float vcap, float icap)
{
    esr_i_hist[esr_idx] = icap;
    esr_v_hist[esr_idx] = vcap;
    uint8_t old = (uint8_t)((esr_idx + 1U) % 3U);   /* 3 拍前写入的位置 = 2 ms 前 */
    esr_idx = old;
    if (esr_fill < 3U) { esr_fill++; return; }

    if (esr_hold_ms > 0U) { esr_hold_ms--; return; }
    if (!cap_guard_en || vcap < cap_pack->v_start_min) return;

    uint8_t cur = (uint8_t)((esr_idx + 2U) % 3U);   /* 刚写入的位置 */
    float di = esr_i_hist[cur] - esr_i_hist[old];
    if (fabsf(di) < PWR_ESR_DI_MIN) return;

    float dv      = esr_v_hist[cur] - esr_v_hist[old];
    float r_raw   = dv / di;
    float r_nom   = cap_pack->esr_ohm;
    pwr_est.esr_last_raw = r_raw;
    esr_hold_ms   = PWR_ESR_HOLD_MS;

    if ((r_raw < r_nom * PWR_ESR_REJ_LO) || (r_raw > r_nom * PWR_ESR_REJ_HI)) return;

    float r_new = pwr_est.esr_est_ohm + PWR_ESR_ALPHA * (r_raw - pwr_est.esr_est_ohm);
    pwr_est.esr_est_ohm = clampf(r_new, r_nom * PWR_ESR_LIM_LO, r_nom * PWR_ESR_LIM_HI);
    if (pwr_est.esr_upd_cnt < 0xFFFFU) pwr_est.esr_upd_cnt++;
}

/* ======================================================================
 *                         5. 可用能量与可用功率
 * ====================================================================== */
static void Update_Capability(const LossModel_t *m, float vin, uint8_t run)
{
    const float esr   = pwr_est.esr_est_ohm;
    const float v_ocv = cap_st.v_ocv;

    /* ---- 母线侧可用能量 E ---- */
    float v_cut = cap_pack->v_cutoff;
    float e_cap = 0.5f * pwr_est.c_est_f * (v_ocv * v_ocv - v_cut * v_cut);
    if (e_cap < 0.0f) e_cap = 0.0f;

    float eta = PWR_EST_ETA_DEFAULT;
    if (m->valid)
    {
        /* 按“电容侧 0.5 × i_cap_max、当前 V_OCV”的典型放电工况算效率 */
        float ih = 0.5f * cap_pack->i_cap_max;
        float vl = v_ocv - ih * esr;
        if (vl > 1.0f)
        {
            PCMC_Mode_t md = PCMC_PickMode(vin, vl);
            float g  = PCMC_Gain(md, vin, vl);
            float pc = vl * ih;
            float l  = Loss_Conv(m, -ih * g, (md != MODE_BUCK) ? LOSS_BB : LOSS_BUCK);
            eta = clampf((pc - l) / pc, PWR_EST_ETA_MIN, PWR_EST_ETA_MAX);
        }
    }
    pwr_est.eta_dis   = eta;
    pwr_est.e_avail_j = e_cap * eta;

    /* ---- 母线侧可用放电功率 P_avail ---- */
    if (!run || !pwr_lim.dis_en)
    {
        pwr_est.p_avail_w = 0.0f;
        return;
    }

    float i_dis = pwr_lim.i_dis_lim;              /* 已含电容低电量、母线欠/过压降额 */
    float v_ld  = v_ocv;
    float i_cap = 0.0f;
    float g     = 1.0f;
    PCMC_Mode_t md = MODE_BUCK;

    /* 端电压与电流相互依赖：迭代两次（第 1 次按空载电压估，第 2 次按满流压降修正） */
    for (uint8_t k = 0U; k < 2U; k++)
    {
        float vg = (v_ld > 1.0f) ? v_ld : 1.0f;
        md    = PCMC_PickMode(vin, vg);
        g     = PCMC_Gain(md, vin, vg);
        float i_l_lim = I_max / g;
        i_cap = (i_dis < i_l_lim) ? i_dis : i_l_lim;
        v_ld  = v_ocv - i_cap * esr;
    }
    if (v_ld < 0.0f) v_ld = 0.0f;

    float p_cap = v_ld * i_cap;
    float p_bus = m->valid
                ? (p_cap - Loss_Conv(m, -i_cap * g, (md != MODE_BUCK) ? LOSS_BB : LOSS_BUCK))
                : (p_cap * PWR_EST_ETA_DEFAULT);
    pwr_est.p_avail_w = (p_bus > 0.0f) ? p_bus : 0.0f;
}

/* ======================================================================
 *                         6. 对外接口
 * ====================================================================== */
void PwrEst_Init(void)
{
    pwr_est.loss         = board_cfg->loss;
    pwr_est.p_loss_w     = 0.0f;
    pwr_est.p_chassis_w  = 0.0f;
    pwr_est.p_avail_w    = 0.0f;
    pwr_est.e_avail_j    = 0.0f;
    pwr_est.eta_dis      = PWR_EST_ETA_DEFAULT;
    pwr_est.c_est_f      = cap_pack->c_nom_f;
    pwr_est.esr_est_ohm  = cap_pack->esr_ohm;
    pwr_est.c_upd_cnt    = 0U;
    pwr_est.esr_upd_cnt  = 0U;
    pwr_est.c_last_raw_f = 0.0f;
    pwr_est.esr_last_raw = 0.0f;

    pwr_cal.seq = 0U;
    Cal_Reset();

    loss_acc     = 0.0f;
    loss_cnt     = 0U;
    c_seg_active = 0U;
    quiet_ms     = 0U;
    esr_idx      = 0U;
    esr_fill     = 0U;
    esr_hold_ms  = 0U;
}

void PwrEst_Tick_1ms(void)
{
    const float vin  = measure[ADC_CH_VIN];
    const float ibat = measure[ADC_CH_IBAT];
    const float il   = measure[ADC_CH_IL];
    const float icap = measure[ADC_CH_ICAP];
    const float vcap = measure[ADC_CH_VCAP];
    const float pin  = Sampling.P_In;
    const float pcap = Sampling.P_Cap;
    const float d    = pin - pcap;

    const uint8_t run = (pwm_enabled && (sys_state == SYS_RUN)) ? 1U : 0U;
    const uint8_t bb  = (pcmc_mode != MODE_BUCK) ? 1U : 0U;

    LossModel_t m = pwr_est.loss;       /* 取本拍快照：调试器在线修改不会读到半截 */

    /* 1. 损耗补偿 */
    float pl = m.valid ? Loss_Eval(&m, il, bb ? LOSS_BB : LOSS_BUCK, run) : 0.0f;
    pwr_est.p_loss_w    = pl;
    pwr_est.p_chassis_w = d - pl;
    loss_acc += pl;
    loss_cnt++;

    /* 2. 标定窗口 */
    Cal_Update(d, pin, pcap, il, vin, vcap, ibat, bb, run);

    /* 3. 在线辨识 */
    Ident_Capacitance(vcap, icap);
    Ident_Esr(vcap, icap);

    /* 4. 可用能量 / 可用功率 */
    Update_Capability(&m, vin, run);
}

float PwrEst_TakeLossAvg(void)
{
    float avg = (loss_cnt > 0U) ? (loss_acc / (float)loss_cnt) : pwr_est.p_loss_w;
    loss_acc = 0.0f;
    loss_cnt = 0U;
    return avg;
}
