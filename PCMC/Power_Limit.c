/**
 * @file    Power_Limit.c
 * @brief   输入功率限制环实现（68 kHz 控制中断内调用，运行在 CCMRAM）
 *
 * 结构：P_lim     = min(P_set, I_in_max × V_IN) × 充电欠压降额 (18.5 → 16.0 V)
 *       i_dis_lim = dis_en × Cap 放电限流 × 放电欠压降额 (17.8 → 16.8 V) × 过压降额 (27.0 → 28.0 V)
 *       e         = (P_lim − P_in) / V_CAP            （误差折算到电容侧电流，带宽与电压无关）
 *       i_int    += ki × e                            （条件积分抗饱和：顶到跟踪天花板时停止向上积分）
 *       i_cap_lim = clamp(i_int + kp × e, −i_dis_lim, hi_out)
 *
 * 三端口工作原理（P_in 为底盘 + 超电总输入功率）：
 *   底盘功率 < P_lim → P_in 偏小 → i_cap_lim > 0 → 电容吸收富余功率充电
 *   底盘功率 > P_lim → P_in 偏大 → kp 首拍立出负电流 + 积分补足，总输入锁在 P_lim
 */
#include "Power_Limit.h"
#include "Power_Function.h"   /* CCM_FUNC、Sampling */
#include "User_Task.h"        /* clampf */

volatile PwrLim_t pwr_lim = {
    PWR_P_SET_DEFAULT, PWR_I_IN_MAX_DEFAULT, PWR_KP_DEFAULT, PWR_KI_DEFAULT,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U
};

/* 清零积分与输出状态：未发波 / 故障时调用，保证每次起波都从 0 A 软启动 */
CCM_FUNC void PwrLim_Reset(void)
{
    pwr_lim.i_int     = 0.0f;
    pwr_lim.i_cap_lim = 0.0f;
}

/**
 * @brief  输入功率环单拍更新（双向 PI）
 * @param  vin          输入母线电压 measure[0]
 * @param  ibat         输入电流 measure[1]（当前直接用同拍 Sampling.P_In，保留此参数便于以后切换）
 * @param  vcap         电容电压 measure[4]
 * @param  i_cap_track  电压环当前指令折算到电容侧 = P_loop.OUT / G（用于充电/浮充防积分饱和）
 * @param  i_dis_max    电容低电量允许的最大放电电流 cap_st.i_dis_max (A，正数)
 * @return 电容侧电流上限 (A)：> 0 充电上限，< 0 要求放电
 */
CCM_FUNC float PwrLim_Update(float vin, float ibat, float vcap, float i_cap_track, float i_dis_max)
{
    (void)ibat;
    pwr_lim.p_in = Sampling.P_In;   /* = V_IN × I_BAT，ADC_Sample() 同拍算好 */

    /* 1. 充电生效功率上限 = min(功率给定, 电流给定 × V_IN) × 充电欠压降额 (18.5 → 16.0 V) */
    float p_lim  = pwr_lim.p_set;
    float p_ilim = pwr_lim.i_in_max * vin;
    if (p_ilim < p_lim) p_lim = p_ilim;
    float uv_chg = clampf((vin - PWR_VIN_DROOP_LO) * (1.0f / (PWR_VIN_DROOP_HI - PWR_VIN_DROOP_LO)),
                          0.0f, 1.0f);
    p_lim *= uv_chg;
    pwr_lim.p_lim = p_lim;

    /* 2. 允许的最大放电电流 = 放电使能 × 电容低电量限流 × 放电欠压降额 (17.8 → 16.8 V) × 过压降额 (27 → 28 V)
     *    - 17.8 V 以上保留 100% 放电能力应对突载暂降；
     *    - ≤ 16.8 V 或 ≥ 28.0 V 时放电上限归零，当拍截断反向电流，外部断电时干净掉入 16.5 V UVLO */
    float i_dis = 0.0f;
    if (pwr_lim.dis_en)
    {
        float uv_dis = clampf((vin - PWR_VIN_DIS_UV_LO) * (1.0f / (PWR_VIN_DIS_UV_HI - PWR_VIN_DIS_UV_LO)),
                              0.0f, 1.0f);
        float ov     = clampf((PWR_VIN_OVP_HI - vin) * (1.0f / (PWR_VIN_OVP_HI - PWR_VIN_OVP_LO)),
                              0.0f, 1.0f);
        i_dis = clampf(i_dis_max, 0.0f, PWR_I_CAP_MAX) * uv_dis * ov;
    }
    pwr_lim.i_dis_lim = i_dis;

    /* 3. 功率误差折算到电容侧电流 (A)：dP_in/dI_cap ≈ V_CAP/η，归一化后带宽与电压无关 */
    float e      = (p_lim - pwr_lim.p_in) / clampf(vcap, 3.0f, 30.0f);
    float p_term = pwr_lim.kp * e;

    /* 4. 跟踪上限只限制充电方向（i_cap_track < 0 放电时上限保持 +0.5 A，确保甩载能立刻抬回不卡死） */
    float track_pos = (i_cap_track > 0.0f) ? i_cap_track : 0.0f;
    float hi_out    = clampf(track_pos + PWR_TRACK_MARGIN_A, -i_dis, PWR_I_CAP_MAX);

    /* 5. 条件积分抗饱和：仅在输出顶到天花板且误差仍为正时停止向上积分（浮充时 i_int 停在接近 0 A，
     *    突载首拍无死区、且绝不把负向 p_term 反向卷进积分器）；欠压/过压收缩 i_dis 时当拍同步截断 */
    float i_int = pwr_lim.i_int + pwr_lim.ki * e;
    if ((i_int + p_term > hi_out) && (e > 0.0f))
    {
        float cap_int = hi_out - p_term;
        i_int = (cap_int < pwr_lim.i_int) ? pwr_lim.i_int : cap_int;
    }
    i_int = clampf(i_int, -i_dis, hi_out);
    pwr_lim.i_int = i_int;

    /* 6. PI 总输出钳位在 [−i_dis, hi_out] */
    pwr_lim.i_cap_lim = clampf(i_int + p_term, -i_dis, hi_out);
    return pwr_lim.i_cap_lim;
}

