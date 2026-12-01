/**
 * @file    Power_Function.c
 * @brief   PCMC 底层定版实现（精简清晰版）：
 *            1. ADC 采样、线性标定与一阶低通（ADC_Init / ADC_Sample）
 *            2. 峰值电流 → DAC4 锯齿波斜坡控制（PCMC_SetPeakCurrent / PCMC_CalcStep / PCMC_Offset）
 *            3. 三模式 HRTIM 寄存器配置、条件占空比限压与迟滞切换
 *
 * 中断说明：68 kHz HRTIM Master 中断与 1 kHz TIM6 中断同为 NVIC 优先级 (1,0)，
 *           不会互相抢占，共享变量无需额外关中断保护。
 */
#include "Power_Function.h"
#include "User_Task.h"
#include "Board_Config.h"

#include "adc.h"
#include "hrtim.h"
#include "opamp.h"
#include <math.h>
/* ======================================================================
 *                          1. ADC 采样与标定
 * ====================================================================== */

/* ADC1/ADC2 由 HRTIM Master CMP1 每开关周期（272 kHz）触发一次；
 * Master 每 4 个周期进一次中断（68 kHz），正好处理 4 组 DMA 数据 */
#define Master_Count  4
#define LPF_A   0.2f   /* 一阶低通系数（fs = 68 kHz 时截止频率 fc ≈ 2.4 kHz） */

volatile uint32_t hadc1_DMA[Master_Count][3];   /* [0]=V_IN(OPAMP1)  [1]=I_BAT(CH3)   [2]=I_L(CH11) */
volatile uint32_t hadc2_DMA[Master_Count][2];   /* [0]=I_CAP(CH4)    [1]=V_CAP(OPAMP2)              */
volatile struct Parameter Sampling = {0};

/* 线性标定系数：物理量 = k × 原始ADC码 + b（可用 raw_long[] 配合万用表回归标定） */
typedef struct { float k, b; } Cal_t;
CCM_DATA Cal_t cal[ADC_CH_COUNT] =
{
    [ADC_CH_VIN]  = {  0.0077844f,   0.15454f },   /* V_IN  */
    [ADC_CH_IBAT] = { -0.0135568f,  27.662f   },   /* I_BAT（硬件反相） */
    [ADC_CH_IL]   = {  0.013581f,  -27.7126f  },   /* I_L   */
    [ADC_CH_ICAP] = { -0.013691f,   27.9615f  },   /* I_CAP（硬件反相） */
    [ADC_CH_VCAP] = {  0.0077844f,   0.08854f },   /* V_CAP */
};
static CCM_DATA float pcmc_dac_zero_rt   = PCMC_DAC_ZERO_CODE;
static CCM_DATA float pcmc_ibias_rt      = PCMC_IBIAS_A;
static CCM_DATA float pcmc_vcap_ovp_trig = PCMC_VCAP_OVP_TRIG;
static CCM_DATA float pcmc_vcap_limit    = PCMC_VCAP_LIMIT;
/**
 * @brief  模拟前端上电初始化：OPAMP 自校准启动 → ADC 自校准 → 启动循环 DMA
 */
HAL_StatusTypeDef ADC_Init(void)
{
    HAL_OPAMP_SelfCalibrate(&hopamp1);   /* V_IN 跟随 */
    HAL_OPAMP_SelfCalibrate(&hopamp2);   /* V_CAP 跟随 */
    HAL_OPAMP_SelfCalibrate(&hopamp3);   /* 采样跟随 */
    HAL_OPAMP_SelfCalibrate(&hopamp4);   /* 参考偏置跟随 */
    HAL_Delay(10);

    HAL_OPAMP_Start(&hopamp1);
    HAL_OPAMP_Start(&hopamp2);
    HAL_OPAMP_Start(&hopamp3);
    HAL_OPAMP_Start(&hopamp4);

    while (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {}
    while (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) {}
    HAL_Delay(10);
    /* 从 UID 匹配到的 Board_Config 加载本板 5 路标定系数、DAC 零偏与电容过压参数 */
    for (int ch = 0; ch < (int)ADC_CH_COUNT; ch++)
    {
        cal[ch].k = board_cfg->cal[ch].k;
        cal[ch].b = board_cfg->cal[ch].b;
    }
    pcmc_dac_zero_rt   = board_cfg->dac_zero_code;
    pcmc_ibias_rt      = board_cfg->i_bias_a;
    pcmc_vcap_ovp_trig = cap_pack->v_ovp_trig;
    pcmc_vcap_limit    = cap_pack->v_ovp_limit;

    /* 按本板 cal[4] 动态刷写 ADC2 AWD1 (FLT4) 硬件过压阈值（7S≈18.9 V / 9S≈24.2 V） */
    ADC_AnalogWDGConfTypeDef awd_cfg = { 0 };
    awd_cfg.WatchdogNumber  = ADC_ANALOGWATCHDOG_1;
    awd_cfg.WatchdogMode    = ADC_ANALOGWATCHDOG_SINGLE_REG;
    awd_cfg.Channel         = ADC_CHANNEL_VOPAMP2;
    awd_cfg.ITMode          = DISABLE;
    awd_cfg.HighThreshold   = BoardCfg_CalcVcapAwdCode();
    awd_cfg.LowThreshold    = 0U;
    awd_cfg.FilteringConfig = ADC_AWD_FILTERING_NONE;
    if (HAL_ADC_AnalogWDGConfig(&hadc2, &awd_cfg) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)hadc1_DMA, Master_Count * 3);
    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)hadc2_DMA, Master_Count * 2);
    return HAL_OK;
}



volatile float raw4[ADC_CH_COUNT];              /* 4 点平均原始码（68 kHz 更新） */
CCM_BSS volatile float measure[ADC_CH_COUNT];   /* 低通后的五路物理量（控制环使用） */
volatile float raw_long[ADC_CH_COUNT];          /* 4096 点长平均原始码（约 15 ms 更新，用于标定拟合） */
static uint32_t acc[ADC_CH_COUNT], acc_n;

/* 底盘功率累加器：68 kHz 中断里累加，CAN 发送时取平均并清零（两处同为 NVIC (1,0)，不会互相打断） */
static CCM_BSS float    pch_acc;
static CCM_BSS uint32_t pch_cnt;

/**
 * @brief  取出底盘功率在上次调用以来的平均值并清零累加器（CAN 每发一帧调用一次）
 * @return 平均底盘功率 (W)；还没有累加样本时返回当前即时值
 */
float ADC_TakeChassisAvg(void)
{
    float avg = (pch_cnt > 0U) ? (pch_acc / (float)pch_cnt) : Sampling.P_Chassis;
    pch_acc = 0.0f;
    pch_cnt = 0U;
    return avg;
}

/**
 * @brief  68 kHz 采样解算：4 点平均 → 线性标定 → 一阶低通 → measure[] / Sampling
 */
CCM_FUNC void ADC_Sample(void)
{
    uint32_t s[ADC_CH_COUNT] = {0};
    for (int i = 0; i < Master_Count; i++)
    {
        s[ADC_CH_VIN]  += hadc1_DMA[i][0];
        s[ADC_CH_IBAT] += hadc1_DMA[i][1];
        s[ADC_CH_IL]   += hadc1_DMA[i][2];
        s[ADC_CH_ICAP] += hadc2_DMA[i][0];
        s[ADC_CH_VCAP] += hadc2_DMA[i][1];
    }

    for (int ch = 0; ch < (int)ADC_CH_COUNT; ch++)
    {
        raw4[ch]     = s[ch] * (1.0f / Master_Count);
        float x      = cal[ch].k * raw4[ch] + cal[ch].b;
        measure[ch] += LPF_A * (x - measure[ch]);
        acc[ch]     += s[ch];
    }

    /* 每 1024 × 4 = 4096 次采样更新一次长平均，方便标定读取 */
    if (++acc_n >= 1024U)
    {
        for (int ch = 0; ch < (int)ADC_CH_COUNT; ch++)
        {
            raw_long[ch] = acc[ch] * (1.0f / 4096.0f);
            acc[ch] = 0U;
        }
        acc_n = 0U;
    }

    Sampling.Vin   = measure[ADC_CH_VIN];
    Sampling.I_bat = measure[ADC_CH_IBAT];
    Sampling.Il    = measure[ADC_CH_IL];
    Sampling.I_cap = measure[ADC_CH_ICAP];
    Sampling.Vcap  = measure[ADC_CH_VCAP];
    Sampling.P_In  = measure[ADC_CH_VIN]  * measure[ADC_CH_IBAT];
    Sampling.P_Cap = measure[ADC_CH_ICAP] * measure[ADC_CH_VCAP];
    /* 底盘功率 = 总输入 − 超电电容侧功率：包含超电变换器损耗，比电机实际功率略大（偏保守） */
    Sampling.P_Chassis = Sampling.P_In - Sampling.P_Cap;

    /* 累加供 CAN 回传求周期平均：每拍只多一次加法和一次计数 */
    pch_acc += Sampling.P_Chassis;
    pch_cnt++;
}

/* ======================================================================
 *                   2. 峰值电流 → DAC4 锯齿波斜坡控制
 * ====================================================================== */

/**
 * @brief  更新 DAC4（COMP5 阈值）与 DAC1（PA5 示波器观测）的锯齿波起点和步进
 * @param  il_peak_a  CNT = 0 时刻的锯齿波起点电流 (A)（= 平均电流指令 + PCMC_Offset）
 * @param  step_data  每步下降量（12.4 定点，16 = 1 LSB），由 PCMC_CalcStep() 计算
 * @return 实际写入寄存器的 12 位起点码值（200 ~ 3900）
 */
CCM_FUNC uint32_t PCMC_SetPeakCurrent(float il_peak_a, uint32_t step_data)
{
    il_peak_a = clampf(il_peak_a, -20.0f, 24.0f);
    if (step_data > 800U) step_data = 800U;

    /* 电流指令 → 12 位 DAC 码值（+0.5f 做四舍五入） */
    int32_t rst = (int32_t)(pcmc_dac_zero_rt + il_peak_a * PCMC_DAC_LSB_PER_A + 0.5f);

    /* 起点至少比整周期 20 步的总下降量高 60 码，防止锯齿波减到 0 以下发生回绕 */
    int32_t ramp_span = (int32_t)((step_data * 20U) >> 4);
    int32_t rst_min   = ramp_span + 60;

    if (rst < rst_min) rst = rst_min;
    rst = clampi(rst, 200, 3900);

    /* 拼装递减锯齿波控制字，同时写入控制通道 DAC4 和观测通道 DAC1(PA5) */
    uint32_t str_val = (step_data << DAC_STR1_STINCDATA1_Pos)
                     | DAC_SAWTOOTH_POLARITY_DECREMENT
                     | ((uint32_t)rst << DAC_STR1_STRSTDATA1_Pos);
    DAC4->STR1 = str_val;
    DAC1->STR2 = str_val;
    return (uint32_t)rst;
}

/**
 * @brief  计算斜坡补偿步进（12.4 定点格式，16 = 1 LSB/步）
 * @note   - Buck 模式：占空比高时次谐波增益陡增，按二次曲线从 160 平滑增到 468（d=0.90）
 *         - BB / Boost 模式：固定 200（约 0.92 A/µs），在准直通段给 DAC4 足够下降斜率，
 *           防止 I_L 平走时 COMP5 贴阈值反复翻转（消除脉冲劈裂），且全区间无次谐波振荡
 */
CCM_FUNC uint32_t PCMC_CalcStep(PCMC_Mode_t mode, float vin, float vcap)
{
    if (mode == MODE_BUCK)
    {
        float d = clampf(vcap / clampf(vin, 15.0f, 30.0f), 0.0f, 0.90f);
        return (uint32_t)(160.0f + 380.0f * d * d);
    }
    return 220U;
}

/**
 * @brief  峰值电流前馈补偿：斜坡下降量 + 电感半纹波 − 关断延迟过冲 − 静态零偏 (A)
 * @note   用法：il_peak = I_avg_cmd + PCMC_Offset(...)。
 *         - ramp_drop    ：从 CNT=0 到受控开关关断时刻，DAC4 锯齿波已下降的电流
 *         - pk_minus_avg ：关断瞬间电感峰值电流相对周期平均电流的差值（Buck 大，准直通 BB 小）
 *         - delay_over   ：运放 + COMP5 + EEV9 + 驱动/MOS 关断延迟期间电感多冲上去的电流 (dI/dt × t_delay)
 *         - PCMC_IBIAS_A ：DAC4 与电流采样链路的固定零点偏置
 *         补齐后 Buck / BB 全区间 P_loop.OUT 与实测 I_L 偏差 < ±0.15 A，且模式切换无电流台阶。
 */
CCM_FUNC float PCMC_Offset(PCMC_Mode_t mode, float vin, float vcap, uint32_t step)
{
    vin  = clampf(vin,  12.0f, 40.0f);
    vcap = clampf(vcap,  1.0f, 30.0f);
    float d;
    float didt;          /* 受控开关开通期间电感电流上升斜率 dI_L/dt (A/s) */
    float pk_minus_avg;  /* 关断瞬间电感电流相对周期均值的差值 (A) */
    if (mode == MODE_BUCK)
    {
        d            = clampf(vcap / vin, 0.05f, 0.92f);
        float vl_on  = clampf(vin - vcap, 0.0f, 30.0f);
        didt         = vl_on* (1.0f / PCMC_L_H);
        pk_minus_avg = 0.5f * didt * (d * PCMC_TSW_S);
    }
    else if (mode == MODE_BUCK_BOOST)
    {
        /* 准直通 BB 三段折线：开通段(0..d, V_L=Vin)、直通段(d..da, V_L=Vin-Vcap)、续流段(da..1, V_L=-Vcap)
         * 计算 Q4 关断时刻电流 i1 相对周期平均电流 iavg 的精确差值 */
        float da     = clampf(pcmc_bb_da, PCMC_BB_DA_MIN, PCMC_BB_DA_MAX);
        d            = clampf(1.0f - da * vin / vcap, 0.05f, 0.45f);
        didt         = vin * (1.0f / PCMC_L_H);
        float i1_n   = vin * d;
        float i2_n   = i1_n + (vin - vcap) * (da - d);
        float iavg_n = 0.5f * (i1_n * d + (i1_n + i2_n) * (da - d) + i2_n * (1.0f - da));
        pk_minus_avg = (i1_n - iavg_n) * (PCMC_TSW_S / PCMC_L_H);
    }
    else /* MODE_BOOST */
    {
        d            = clampf(1.0f - vin / vcap, 0.05f, 0.45f);
        didt         = vin * (1.0f / PCMC_L_H);
        pk_minus_avg = 0.5f * didt * (d * PCMC_TSW_S);
    }
    float a_step     = (float)step / PCMC_DOWN_I;                                   /* 单步下降电流 (A/步) */
    float ramp_drop  = a_step * ((float)PCMC_CMP1_HW / 1000.0f + d * PCMC_STEPS);   /* 锯齿波已下降量 */
    float delay_over = didt * PCMC_TDELAY_S;                                        /* 关断传播延迟过冲 */
    return ramp_drop + pk_minus_avg - delay_over - pcmc_ibias_rt;
}

/* ======================================================================
 *                       3. 三模式 HRTIM 配置与切换
 * ====================================================================== */

CCM_DATA volatile PCMC_Mode_t pcmc_mode = MODE_BUCK;
CCM_DATA volatile float pcmc_bb_da = PCMC_BB_DA_MIN;//BUCK-BOOST 下 A 桥占空比

/**
 * @brief  BB 下 A 桥占空比自适应：D_A = clamp(r × (1 − D_B目标), 0.70, 0.815)，r = Vcap / Vin
 
 * @note   让 Q4 占空比始终保持约 15%，避免进入/退出 BB 时贴着最小导通时间失去调节能力；
 *         r ≥ 0.959 时 D_A 顶到 0.815（CMP3 = 16800，即用户的 84% 设定）。
 *         只在 BB 模式下写 Timer B CMP3（预装载，Master 更新时生效）。
 */
CCM_FUNC void PCMC_UpdateBBDuty(float vin, float vcap)
{
    float r  = clampf(vcap, 0.0f, 30.0f) / clampf(vin, 15.0f, 30.0f);
    float da = clampf(r * (1.0f - PCMC_BB_DB_TARGET), PCMC_BB_DA_MIN, PCMC_BB_DA_MAX);
    pcmc_bb_da = da;
    if (pcmc_mode == MODE_BUCK_BOOST)
    {
        HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B].CMP3xR =
            PCMC_CMP1_HW + (uint32_t)(da * (float)PCMC_PWM_COUNTER);
    }
}

/**
 * @brief  按模式更新 Timer B / Timer D 的 CMP3 和输出置位/复位源
 * @note   不改动 CMP1(500) 和 CMP4(2000)，两桥共用开通点与消隐窗口。
 *         TB1 = Q1（A 桥上管），TD1 = Q2（B 桥上管），下管 Q3/Q4 硬件互补输出。
 *
 *         | 模式  | Q1 (TB1)                         | Q2 (TD1)                            | 受控开关 |
 *         |-------|----------------------------------|-------------------------------------|----------|
 *         | Buck  | CMP1 开，EEV9 / CMP3(19400) 关   | 常通（飞跨电荷泵维持自举）          | Q1       |
 *         | BB    | CMP1 开，CMP3(自适应) 关，D_A 0.70~0.815 | CMP1 关(=Q4开)，EEV9 / CMP3 开      | Q4       |
 *         | Boost | 常通（飞跨电荷泵维持自举）       | CMP1 关(=Q4开)，EEV9 / CMP3 开      | Q4       |
 */
CCM_FUNC void PCMC_ApplyModeRegs(PCMC_Mode_t mode)
{
    HRTIM_Timerx_TypeDef *TB = &HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B];
    HRTIM_Timerx_TypeDef *TD = &HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_D];

    if (mode == MODE_BUCK)
    {
        TB->CMP3xR = PCMC_CMP3_BUCK;
        TD->CMP3xR = PCMC_CMP3_BUCK;
        TB->SETx1R = HRTIM_OUTPUTSET_TIMCMP1;
        TB->RSTx1R = HRTIM_OUTPUTRESET_TIMCMP3 | HRTIM_OUTPUTRESET_EEV_9;

        /* 先清复位源再写置位源，确保 Q2 切换瞬间不会误关 */
        TD->RSTx1R = HRTIM_OUTPUTRESET_NONE;
        TD->SETx1R = HRTIM_OUTPUTSET_TIMPER | HRTIM_OUTPUTSET_TIMCMP1 | HRTIM_OUTPUTSET_EEV_9;
    }
    else if (mode == MODE_BUCK_BOOST)
    {
        /* 准直通 BB：A 桥自适应 D_A（0.70~0.815，不接 EEV9），B 桥由 EEV9 做小占空比 PCMC，
         * 每周期中间 Q1+Q2 同时直通，电感电流和纹波大幅降低，实测 22~24 V 效率 95%+ */
        TB->CMP3xR = PCMC_CMP1_HW + (uint32_t)(pcmc_bb_da * (float)PCMC_PWM_COUNTER);
        TD->CMP3xR = PCMC_CMP3_BB_TD;
        TB->SETx1R = HRTIM_OUTPUTSET_TIMCMP1;
        TB->RSTx1R = HRTIM_OUTPUTRESET_TIMCMP3;

        TD->SETx1R = HRTIM_OUTPUTSET_TIMCMP3 | HRTIM_OUTPUTSET_EEV_9;
        TD->RSTx1R = HRTIM_OUTPUTRESET_TIMCMP1;
    }
    else /* MODE_BOOST */
    {
        TB->CMP3xR = PCMC_CMP3_BOOST;
        TD->CMP3xR = PCMC_CMP3_BOOST;

        /* 先清复位源再写置位源，确保 Q1 切换瞬间不会误关（Timer B 计数器仍照常驱动 DAC4 斜坡） */
        TB->RSTx1R = HRTIM_OUTPUTRESET_NONE;
        TB->SETx1R = HRTIM_OUTPUTSET_TIMPER | HRTIM_OUTPUTSET_TIMCMP1 | HRTIM_OUTPUTSET_EEV_9;

        TD->SETx1R = HRTIM_OUTPUTSET_TIMCMP3 | HRTIM_OUTPUTSET_EEV_9;
        TD->RSTx1R = HRTIM_OUTPUTRESET_TIMCMP1;
    }
}

/**
 * @brief  稳态电流变比 G = I_L / I_cap（电感平均电流 / 电容侧平均电流）
 *         Buck: 1.0；准直通 BB: Vcap / (D_A·Vin)（自适应 D_A 0.70~0.815）；Boost: Vcap / Vin
 */
CCM_FUNC float PCMC_Gain(PCMC_Mode_t mode, float vin, float vcap)
{
    vin  = clampf(vin,  8.0f, 40.0f);
    vcap = clampf(vcap, 0.0f, 30.0f);
    if (mode == MODE_BUCK)       return 1.0f;
    if (mode == MODE_BUCK_BOOST) return clampf(vcap / (pcmc_bb_da * vin), 1.0f, 2.5f);
    return clampf(vcap / vin, 1.0f, 3.0f);
}

/**
 * @brief  BB / Boost 条件占空比限压（仅在 V_CAP >= 24.0 V 时介入）
 * @note   正常工况（V_CAP < 24.0 V）下将 TD->CMP3 保持在 10000（47.5%），把逐周期关断权完全交给
 *         COMP5，避免 CMP3 提前截断引发 COMP5 丢周期；一旦过压超过 24.0 V 立即按 25.5 V 理论上限压低 CMP3。
 */
CCM_FUNC void PCMC_ClampBoostDuty(float vin, float vcap)
{
    HRTIM_Timerx_TypeDef *TD = &HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_D];

    if (vcap < pcmc_vcap_ovp_trig)
    {
        TD->CMP3xR = PCMC_CMP3_BB_TD;
        return;
    }

    float da      = (pcmc_mode == MODE_BUCK_BOOST) ? pcmc_bb_da : 1.0f;
    
    float db_max  = 1.0f - da * clampf(vin, 15.0f, 30.0f) / pcmc_vcap_limit;
    uint32_t cmp3 = PCMC_CMP1_HW + (uint32_t)(clampf(db_max, 0.0f, 0.45f) * PCMC_PWM_COUNTER);
    if (cmp3 < PCMC_CMP4_HW + 200U) cmp3 = PCMC_CMP4_HW + 200U;
    TD->CMP3xR = cmp3;
}

/**
 * @brief  上电启波前按当前压比选定初始模式（无迟滞），防止电容预充高压时误用 Buck 启动
 */
PCMC_Mode_t PCMC_PickMode(float vin, float vcap)
{
    if (vin < 8.0f) return MODE_BUCK;
    float r = vcap / vin;
    if (r < PCMC_BB_ENTER_RATIO)    return MODE_BUCK;
    if (r < PCMC_BOOST_ENTER_RATIO) return MODE_BUCK_BOOST;
    return MODE_BOOST;
}

/**
 * @brief  68 kHz 带迟滞与防抖的三模式自动切换
 * @return 1 = 本拍完成了模式切换；0 = 保持原模式
 *
 *           r > 0.89          r > 1.20
 *   BUCK  ──────────→  BB  ──────────→  BOOST
 *         ←──────────      ←──────────
 *           r < 0.85          r < 1.15
 *
 * 连续 8 拍（约 120 µs）满足切换条件后才动作，防止单拍采样毛刺误切换。
 */
CCM_FUNC uint8_t PCMC_UpdateMode(float vin, float vcap)
{
    static uint8_t hold_cnt = 0U;

    if (vin < 15.0f || vcap < 3.0f)
    {
        hold_cnt = 0U;
        return 0U;
    }

    float r = vcap / vin;
    PCMC_Mode_t next = pcmc_mode;

    if (pcmc_mode == MODE_BUCK)
    {
        if (r > PCMC_BB_ENTER_RATIO)         next = MODE_BUCK_BOOST;
    }
    else if (pcmc_mode == MODE_BUCK_BOOST)
    {
        if      (r < PCMC_BB_EXIT_RATIO)     next = MODE_BUCK;
        else if (r > PCMC_BOOST_ENTER_RATIO) next = MODE_BOOST;
    }
    else /* MODE_BOOST */
    {
        if (r < PCMC_BOOST_EXIT_RATIO)       next = MODE_BUCK_BOOST;
    }

    if (next == pcmc_mode)
    {
        hold_cnt = 0U;
        return 0U;
    }
    if (++hold_cnt < 8U) return 0U;

    hold_cnt  = 0U;
    pcmc_mode = next;
    PCMC_UpdateBBDuty(vin, vcap);   /* 切入 BB 当拍即按当前压比算出自适应 D_A */
    PCMC_ApplyModeRegs(next);
    return 1U;
}
