/**
 * @file    Cap_Protect.c
 * @brief   超级电容组保护层实现（动态电容规格 + 短路保护 + 电容组断连保护）
 */
#include "Cap_Protect.h"
#include "Board_Config.h"
#include "Power_Function.h"   /* CCM_FUNC */
#include <math.h>

volatile Cap_State_t cap_st       = { 0.0f, CAP_I_TRICKLE, 0.0f, 0U };
volatile uint8_t     cap_guard_en = 1U;

/* 1 kHz 电容断连滑动窗口缓存 */
static float   disc_v_hist[CAP_DISC_WIN_MS];
static float   disc_i_hist[CAP_DISC_WIN_MS];
static uint8_t disc_idx        = 0U;
static uint8_t disc_hi_hold_ms = 0U;

CCM_FUNC float Cap_GetOCV(float vcap, float icap)
{
    return vcap - icap * cap_pack->esr_ohm;
}

CCM_FUNC void Cap_UpdateLimit(float vcap, float icap)
{
    float v = Cap_GetOCV(vcap, icap);
    cap_st.v_ocv = v;

    const float v_low = cap_pack->v_low;
    const float v_cut = cap_pack->v_cutoff;
    const float i_max = cap_pack->i_cap_max;

    if (v >= v_low)
    {
        cap_st.i_chg_max = i_max;
        cap_st.i_dis_max = i_max;
    }
    else if (v > v_cut)
    {
        float k = (v - v_cut) / (v_low - v_cut);
        cap_st.i_chg_max = CAP_I_TRICKLE + (i_max - CAP_I_TRICKLE) * k;
        cap_st.i_dis_max = i_max * k;
    }
    else
    {
        cap_st.i_chg_max = CAP_I_TRICKLE;
        cap_st.i_dis_max = 0.0f;
    }
}

CCM_FUNC uint8_t Cap_CheckShort(float vcap, float icap)
{
    if (vcap <= CAP_SCP_V && icap >= CAP_SCP_I)
    {
        if (cap_st.scp_cnt < 255U) cap_st.scp_cnt++;
    }
    else
    {
        cap_st.scp_cnt = 0U;
    }
    return (cap_st.scp_cnt >= CAP_SCP_CNT) ? 1U : 0U;
}

uint8_t Cap_StartAllowed(float vcap)
{
    return (!cap_guard_en || vcap >= cap_pack->v_start_min) ? 1U : 0U;
}

/**
 * @brief  清零断连检测窗口（每次起波进入 SYS_RUN 前调用，避免首拍误跳）
 */
void Cap_ResetDisconnect(float v_ocv_init)
{
    for (uint8_t i = 0U; i < CAP_DISC_WIN_MS; i++)
    {
        disc_v_hist[i] = v_ocv_init;
        disc_i_hist[i] = 0.0f;
    }
    disc_idx        = 0U;
    disc_hi_hold_ms = (v_ocv_init > CAP_DISC_DROP_HI) ? 20U : 0U;
}

/**
 * @brief  1 kHz 电容组断连检测（在 TIM6 的 SYS_RUN 状态调用）
 * @retval 1 = 确认电容组断连，应立即关波并锁存 FAULT_CAP_DISC；0 = 正常
 */
uint8_t Cap_CheckDisconnect_1ms(float vcap, float icap, float out_cmd)
{
    if (!cap_guard_en) return 0U;

    float v_ocv = Cap_GetOCV(vcap, icap);
    float v_old = disc_v_hist[disc_idx];

    disc_v_hist[disc_idx] = v_ocv;
    disc_i_hist[disc_idx] = icap;
    disc_idx = (uint8_t)((disc_idx + 1U) % CAP_DISC_WIN_MS);

    /* 直接对 5 拍求和算电荷 ΔQ (C)，零浮点累加漂移 */
    float q_5ms = 0.0f;
    for (uint8_t i = 0U; i < CAP_DISC_WIN_MS; i++)
    {
        q_5ms += disc_i_hist[i];
    }
    q_5ms *= 0.001f;

    /* 判据 A：5 ms 内 V_OCV 突变 > 2.5 V 且净电荷 < 0.25 C（等效容值 < 0.1 F，远小于 6.67 F） */
    if ((fabsf(v_ocv - v_old) > CAP_DISC_DV_TH) && (fabsf(q_5ms) < CAP_DISC_DQ_MAX))
    {
        return 1U;
    }

    /* 判据 B：放电期间电容电压从 > 8 V 在 20 ms 内骤塌至 < 3 V */
    if (vcap > CAP_DISC_DROP_HI)
    {
        disc_hi_hold_ms = 20U;
    }
    else if (disc_hi_hold_ms > 0U)
    {
        disc_hi_hold_ms--;
        if ((out_cmd < -0.5f) && (vcap < CAP_DISC_DROP_LO))
        {
            return 1U;
        }
    }

    return 0U;
}