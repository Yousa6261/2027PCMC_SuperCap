/**
 * @file    User_Task.c
 * @brief   第 5 步上车定版功率控制任务层：
 *            - 上电按 96 位 UID 自动加载板卡标定与电容组规格（BoardCfg_Init）
 *            - 68 kHz 主控制环（CCMRAM）：三模式切换 → 双向 PI 功率环 + 电压环 → DAC4 峰值电流控制
 *            - 1 kHz 守护与状态机（TIM6）：上电自检 → 非阻塞软启波 → 故障分级恢复 → 断联保护 → CAN/蜂鸣器
 *            - HRTIM(1,0)、TIM6(1,0)、FDCAN2(1,0) 同级互不抢占，无锁共享变量
 */
#include "User_Task.h"
#include "Board_Config.h"
#include "Can_Comm.h"
#include "Buffer_Loop.h"
#include "Pwr_Est.h"
#include "Power_Function.h"
#include "Cap_Protect.h"
#include "Power_Limit.h"
#include "Buzzer.h"
#include "PID.h"
#include "comp.h"
#include "dac.h"
#include "hrtim.h"
#include "tim.h"
#include <math.h>

/* ---------------- DAC 斜坡参数（68 kHz 与 1 kHz 共享） ---------------- */
CCM_DATA uint32_t dac_step_auto = 200U;
CCM_DATA uint32_t DAC_step_RST  = 0U;

/* ---------------- 电压闭环与运行状态 ---------------- */
CCM_BSS PID P_loop;
float P_pid[3] = { 0.3f, 0.0005f, 0.0f };
float V_target = 23.0f;                   /* PowerControl_Init() 内自动刷为 cap_pack->v_target */

volatile SysState_t sys_state     = SYS_INIT;
volatile SysFault_t pwm_fault     = FAULT_NONE;
volatile uint8_t    pwm_enabled   = 0U;
volatile uint8_t    auto_start_en = 1U;   /* 上车默认自动自检启波；台架想手动启波置 0 */
volatile uint8_t    uid_bypass_en = 0U;   /* 未注册新板默认禁启（保证 7S/9S 安全与先标定） */
volatile uint8_t    cal_force_standby = 0U;   /* 标定 A/B 切换用的调试待机开关 */
volatile float      I_max         = 10.0f;
volatile float      I_min         = -0.5f;
static   float      v_ref_now     = 0.0f;

/* 状态机内部计时与重试计数（均在 TIM6 1 kHz 中维护） */
static uint16_t state_ms         = 0U;
static uint16_t check_ok_ms      = 0U;
static uint16_t zero_err_ms      = 0U;
static uint16_t recover_ms       = 0U;
static uint16_t run_clean_ms     = 0U;
static uint8_t  hw_flt_retry_cnt = 0U;

extern volatile uint32_t Dac_start;

/* 统一安全停波出口：立即关四管 PWM、复位环路状态并切换状态机 */
static CCM_FUNC void Sys_StopPwm(SysFault_t fault_code, SysState_t next_state)
{
    /* 直接写 ODISR 关断四路输出（不经 HAL 句柄锁，保护动作不会因句柄占用被跳过）；空闲电平为低 */
    HRTIM1->sCommonRegs.ODISR = HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 |
                                HRTIM_OUTPUT_TD1 | HRTIM_OUTPUT_TD2;
    pwm_enabled = 0U;
    Dac_start   = 0U;
    PID_Reset(&P_loop);
    PwrLim_Reset();
    pwm_fault   = fault_code;
    sys_state   = next_state;
    state_ms    = 0U;
    check_ok_ms = 0U;
    recover_ms  = 0U;
    CanComm_ConsumeClearReq();
}

/**
 * @brief  功率级上电初始化：UID 识别 → ADC(含动态 AWD1) → DAC/COMP/PID → HRTIM → 蜂鸣器 → FDCAN2 → TIM6
 */
HAL_StatusTypeDef PowerControl_Init(void)
{
    /* 1. 最先识别 96 位 UID 并加载本板标定参数、电容组规格与 CAN 参数 */
    BoardCfg_Init();
    V_target         = cap_pack->v_target;
    I_max            = cap_pack->i_l_max;
    pwr_lim.p_set    = board_cfg->p_set_fallback;
    pwr_lim.i_in_max = board_cfg->i_in_max;
    pwr_lim.dis_en   = 1U;

    /* 2. 模拟前端校准 + 加载 cal[5] + 动态刷写 ADC2 AWD1 硬件过压码值 */
    while (ADC_Init() != HAL_OK) {}

    HAL_DAC_Start(&hdac4, DAC_CHANNEL_1);
    HAL_DAC_Start(&hdac1, DAC_CHANNEL_2);
    HAL_COMP_Start(&hcomp5);
    PID_Init(&P_loop, P_pid[0], P_pid[1], P_pid[2]);

    /* 3. 开启 HRTIM 计数器（此时四路 PWM 仍关闭，等自检通过后才由状态机打开） */
    HAL_HRTIM_WaveformCountStart(&hhrtim1, HRTIM_TIMERID_TIMER_B | HRTIM_TIMERID_TIMER_D);
    HAL_HRTIM_WaveformCountStart_IT(&hhrtim1, HRTIM_TIMERID_MASTER);

    /* 4. 启动无源蜂鸣器与 FDCAN2（FDCAN2 NVIC 在内部统一设为 (1,0)）；TIM7 降至 (2,0) */
    Buzzer_Init();
    (void)CanComm_Init();
    BufLoop_Init();                           /* 缓冲能量外环：从当前保底功率开始，CAN 在线后接管 pwr_lim.p_set */
    PwrEst_Init();                            /* 损耗补偿 / 可用能量与功率估算 / C、ESR 辨识（依赖 board_cfg、cap_pack） */
    HAL_NVIC_SetPriority(TIM7_DAC_IRQn, 2U, 0U);

    HAL_Delay(10);
    __HAL_HRTIM_CLEAR_IT(&hhrtim1, HRTIM_IT_FLT1 | HRTIM_IT_FLT2 | HRTIM_IT_FLT3 |
                                   HRTIM_IT_FLT4 | HRTIM_IT_FLT5);
    fault_src = HW_FLT_NONE;

    sys_state = SYS_INIT;
    state_ms  = 0U;

    HAL_TIM_Base_Start_IT(&htim7);
    HAL_TIM_Base_Start_IT(&htim6);
    return HAL_OK;
}

/* 软件输入欠压保护：V_IN < 16.5 V 连续 10 ms → 进可恢复等待态（适配裁判断底盘电） */
static inline void Under_Voltage(float Voltage)
{
    static uint16_t uvlo_cnt = 0U;
    if (pwm_enabled && (pwm_fault == FAULT_NONE) && (Voltage < VIN_UVLO_TH))
    {
        if (++uvlo_cnt >= VIN_UVLO_MS)
        {
            uvlo_cnt = 0U;
            Sys_StopPwm(FAULT_VIN_UV, SYS_FAULT_WAIT);
        }
    }
    else
    {
        uvlo_cnt = 0U;
    }
}

/* 软件输入过压保护：V_IN > 28.5 V 连续 3 ms → 进可恢复等待态 */
static inline void Over_Voltage(float Voltage)
{
    static uint16_t ovp_cnt = 0U;
    if (pwm_enabled && (pwm_fault == FAULT_NONE) && (Voltage > VIN_OVP_TH))
    {
        if (++ovp_cnt >= VIN_OVP_MS)
        {
            ovp_cnt = 0U;
            Sys_StopPwm(FAULT_VIN_OV, SYS_FAULT_WAIT);
        }
    }
    else
    {
        ovp_cnt = 0U;
    }
}

/* 待机请求：主控 CAN 待机命令，或调试器置 cal_force_standby（标定 A/B 切换） */
static inline uint8_t Sys_StandbyReq(void)
{
    return (cal_force_standby ||
            (can_comm.online && (can_comm.ctrl_mode == CAN_CTRL_STANDBY))) ? 1U : 0U;
}

/* 1 kHz 上电自检 + 非阻塞软启波 + 故障分级恢复状态机（在 TIM6 回调调用） */
static void Sys_StateMachine_1ms(void)
{
    const float vin  = measure[ADC_CH_VIN];
    const float il   = measure[ADC_CH_IL];
    const float icap = measure[ADC_CH_ICAP];
    const float vcap = measure[ADC_CH_VCAP];

    switch (sys_state)
    {
        case SYS_INIT:
            if (++state_ms >= SYS_INIT_WAIT_MS)
            {
                state_ms    = 0U;
                check_ok_ms = 0U;
                zero_err_ms = 0U;
                if (!board_uid_matched && !uid_bypass_en)
                {
                    /* 未注册新板：安全停机，保留采样与 CAN 遥测方便读 UID 和校准 */
                    pwm_fault = FAULT_UID_UNREG;
                    sys_state = SYS_FAULT_LOCK;
                }
                else
                {
                    sys_state = SYS_SELF_CHECK;
                }
            }
            break;

        case SYS_SELF_CHECK:
            /* 1) 未开启自动启波且调试器未置 Dac_start，或收到待机请求 → 保持等待 */
            if ((!auto_start_en && !Dac_start) || Sys_StandbyReq())
            {
                check_ok_ms = 0U;
                zero_err_ms = 0U;
                break;
            }

            /* 2) 电容低于 3 V 禁启（转入可恢复态，预充达标后自动重新自检） */
            if (!Cap_StartAllowed(vcap))
            {
                check_ok_ms = 0U;
                pwm_fault   = FAULT_CAP_LOW_V;
                sys_state   = SYS_FAULT_WAIT;
                break;
            }

            /* 3) 静态电流零偏自检（不检查 I_BAT，因三端口底盘待机可能拉 1~3 A） */
            if ((fabsf(il) > SYS_ZERO_I_MAX_A) || (fabsf(icap) > SYS_ZERO_I_MAX_A))
            {
                check_ok_ms = 0U;
                if (++zero_err_ms >= SYS_ZERO_ERR_MS)
                {
                    Sys_StopPwm(FAULT_ZERO_OFFSET, SYS_FAULT_LOCK);
                }
                break;
            }
            zero_err_ms = 0U;

            /* 4) 输入母线与电容电压均在安全上电窗口，连续稳住 200 ms 进入预装载 */
            if ((vin  >= VIN_START_MIN) && (vin  <= VIN_START_MAX) &&
                (vcap <= cap_pack->v_cap_max + 0.5f))
            {
                if (++check_ok_ms >= SYS_CHECK_HOLD_MS)
                {
                    __HAL_HRTIM_CLEAR_IT(&hhrtim1, HRTIM_IT_FLT1 | HRTIM_IT_FLT2 | HRTIM_IT_FLT3 |
                                                   HRTIM_IT_FLT4 | HRTIM_IT_FLT5);
                    fault_src = HW_FLT_NONE;
                    PID_Reset(&P_loop);
                    PwrLim_Reset();
                    Cap_ResetDisconnect(Cap_GetOCV(vcap, icap));

                    pcmc_mode     = PCMC_PickMode(vin, vcap);
                    PCMC_UpdateBBDuty(vin, vcap);
                    PCMC_ApplyModeRegs(pcmc_mode);
                    HAL_HRTIM_SoftwareUpdate(&hhrtim1, HRTIM_TIMERUPDATE_B | HRTIM_TIMERUPDATE_D);
                    dac_step_auto = PCMC_CalcStep(pcmc_mode, vin, vcap);
                    DAC_step_RST  = PCMC_SetPeakCurrent(0.0f, dac_step_auto);

                    state_ms  = 0U;
                    sys_state = SYS_PRE_START;
                }
            }
            else
            {
                check_ok_ms = 0U;
            }
            break;

        case SYS_PRE_START:
            /* 等待 2 ms 让预装载寄存器与 DAC4 0 A 阈值稳定生效，再开四管 PWM */
            if (++state_ms >= SYS_PRE_START_MS)
            {
                HAL_HRTIM_WaveformOutputStart(&hhrtim1,
                    HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 |
                    HRTIM_OUTPUT_TD1 | HRTIM_OUTPUT_TD2);
                Dac_start    = 1U;
                pwm_enabled  = 1U;
                run_clean_ms = 0U;
                sys_state    = SYS_RUN;
            }
            break;

        case SYS_RUN:
            /* 主控下发待机命令或调试待机开关：无报错和平停波 */
            if (Sys_StandbyReq())
            {
                Sys_StopPwm(FAULT_NONE, SYS_SELF_CHECK);
                break;
            }

            /* 输入软件欠压 / 过压守护 */
            Under_Voltage(vin);
            if (sys_state != SYS_RUN) break;
            Over_Voltage(vin);
            if (sys_state != SYS_RUN) break;

            /* 硬件 HRTIM Fault 检测（OENR 任一位被硬件清零） */
            if ((HRTIM1->sCommonRegs.OENR & 0xCCU) != 0xCCU)
            {
                hw_flt_retry_cnt++;
                if (hw_flt_retry_cnt <= SYS_HW_FLT_MAX_RETRY)
                {
                    Sys_StopPwm(FAULT_HW_HRTIM, SYS_FAULT_WAIT);
                }
                else
                {
                    Sys_StopPwm(FAULT_HW_HRTIM, SYS_FAULT_LOCK);
                }
                break;
            }

            /* 电容组断连检测（5 ms V_OCV 突变 / 放电骤塌 → 立即锁死防拉弧） */
            if (Cap_CheckDisconnect_1ms(vcap, icap, P_loop.OUT))
            {
                Sys_StopPwm(FAULT_CAP_DISC, SYS_FAULT_LOCK);
                break;
            }

            /* 连续稳定运行满 10 s，清零硬件故障重试计数 */
            if (hw_flt_retry_cnt > 0U)
            {
                if (++run_clean_ms >= SYS_HW_FLT_CLEAN_MS)
                {
                    hw_flt_retry_cnt = 0U;
                    run_clean_ms     = 0U;
                }
            }
            break;

        case SYS_FAULT_WAIT:
            if (pwm_fault == FAULT_VIN_UV || pwm_fault == FAULT_VIN_OV)
            {
                /* 欠压 / 过压：等 V_IN 稳定回到 [19.0, 26.5 V] 连续 400 ms 后自动重检启波 */
                if ((vin >= VIN_RECOVER_MIN) && (vin <= VIN_RECOVER_MAX))
                {
                    if (++recover_ms >= SYS_RECOVER_HOLD_MS)
                    {
                        pwm_fault   = FAULT_NONE;
                        recover_ms  = 0U;
                        check_ok_ms = 0U;
                        sys_state   = SYS_SELF_CHECK;
                    }
                }
                else
                {
                    recover_ms = 0U;
                }
            }
            else if (pwm_fault == FAULT_CAP_LOW_V)
            {
                /* 电容低压禁启：一旦被预充到 ≥ 3.2 V（或台架关 cap_guard_en）自动恢复 */
                if (!cap_guard_en || (vcap >= cap_pack->v_start_min + 0.2f))
                {
                    if (++recover_ms >= 200U)
                    {
                        pwm_fault   = FAULT_NONE;
                        recover_ms  = 0U;
                        check_ok_ms = 0U;
                        sys_state   = SYS_SELF_CHECK;
                    }
                }
                else
                {
                    recover_ms = 0U;
                }
            }
            else if (pwm_fault == FAULT_HW_HRTIM)
            {
                /* 硬件 FLT 冷却 1 s 且母线正常后允许限次重试 */
                if ((vin >= VIN_RECOVER_MIN) && (vin <= VIN_RECOVER_MAX))
                {
                    if (++recover_ms >= SYS_HW_FLT_COOL_MS)
                    {
                        pwm_fault   = FAULT_NONE;
                        recover_ms  = 0U;
                        check_ok_ms = 0U;
                        sys_state   = SYS_SELF_CHECK;
                    }
                }
                else
                {
                    recover_ms = 0U;
                }
            }
            break;

        case SYS_FAULT_LOCK:
            /* 致命故障锁死；仅接受主控 CAN 清故障命令（未注册 UID 除非开 uid_bypass_en 否则仍禁启） */
            if (CanComm_ConsumeClearReq())
            {
                if ((pwm_fault != FAULT_UID_UNREG) || board_uid_matched || uid_bypass_en)
                {
                    hw_flt_retry_cnt = 0U;
                    pwm_fault        = FAULT_NONE;
                    check_ok_ms      = 0U;
                    zero_err_ms      = 0U;
                    sys_state        = SYS_SELF_CHECK;
                }
            }
            break;

        default:
            Sys_StopPwm(FAULT_ZERO_OFFSET, SYS_FAULT_LOCK);
            break;
    }
}

/**
 * @brief  HRTIM Master 68 kHz 控制中断回调（CCMRAM）
 */
CCM_FUNC void HAL_HRTIM_RegistersUpdateCallback(HRTIM_HandleTypeDef *hhrtim, uint32_t TimerIdx)
{
    if (TimerIdx != HRTIM_TIMERINDEX_MASTER) return;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    ADC_Sample();

    /* 未发波时：刷新软启动基准与 V_OCV（确保待机/故障态 CAN 回传的可用能量依然准确） */
    if (!pwm_enabled || (sys_state != SYS_RUN))
    {
        v_ref_now    = clampf(measure[ADC_CH_VCAP], 0.0f, cap_pack->v_cap_max);
        cap_st.v_ocv = Cap_GetOCV(measure[ADC_CH_VCAP], measure[ADC_CH_ICAP]);
        PwrLim_Reset();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
        return;
    }

    if (Dac_start && (pwm_fault == FAULT_NONE))
    {
        const float vin  = measure[ADC_CH_VIN];
        const float vcap = measure[ADC_CH_VCAP];
        const float icap = measure[ADC_CH_ICAP];

        /* 0. 电容侧软件短路保护（触发立即关波并永久锁死） */
        if (Cap_CheckShort(vcap, icap))
        {
            Sys_StopPwm(FAULT_CAP_SHORT, SYS_FAULT_LOCK);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
            return;
        }
        Cap_UpdateLimit(vcap, icap);

        /* 1. 三模式自动切换 */
        if (PCMC_UpdateMode(vin, vcap))
        {
            float g_new   = PCMC_Gain(pcmc_mode, vin, vcap);
            P_loop.OUT    = clampf(measure[ADC_CH_ICAP] * g_new, -I_max, I_max);
            dac_step_auto = PCMC_CalcStep(pcmc_mode, vin, vcap);
        }

        /* BB / Boost 自适应 D_A 与条件占空比限压 */
        if (pcmc_mode != MODE_BUCK)
        {
            PCMC_UpdateBBDuty(vin, vcap);
            PCMC_ClampBoostDuty(vin, vcap);
        }

        /* 2. 电压外环 + 双向 PI 功率限幅 */
        float v_tgt = clampf(V_target, 0.0f, cap_pack->v_cap_max);
        v_ref_now   = Ramp_float(v_tgt, v_ref_now, 2e-4f);
        float g     = PCMC_Gain(pcmc_mode, vin, vcap);
        float v_err = (v_ref_now - vcap) * g;

        float i_cap_pwr = PwrLim_Update(vin, measure[ADC_CH_IBAT], vcap, P_loop.OUT / g, cap_st.i_dis_max);
        float i_cap_hi  = (i_cap_pwr < cap_st.i_chg_max) ? i_cap_pwr : cap_st.i_chg_max;
        float i_hi      = clampf(i_cap_hi * g, -I_max, I_max);
        /* 电压环反向下限：不得超过当前允许的放电电流（母线欠压 / 只充电 / 电容低电量截止时为 0），最多 |I_min|，
         * 防止禁止放电时电压环仍以 -0.5 A 向母线倒灌 */
        float i_rev     = pwr_lim.i_dis_lim * g;
        if (i_rev > -I_min) i_rev = -I_min;
        float i_lo      = (i_hi < -i_rev) ? i_hi : -i_rev;
        PID_CAL(&P_loop, v_err, i_hi, i_lo);

        /* 3. 平均电流指令 + 前馈 → 更新 DAC4 锯齿波起点 */
        float i_pk   = P_loop.OUT + PCMC_Offset(pcmc_mode, vin, vcap, dac_step_auto);
        DAC_step_RST = PCMC_SetPeakCurrent(i_pk, dac_step_auto);
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
}

/**
 * @brief  TIM6（1 kHz）守护回调：系统状态机 + 斜坡刷新 + CAN 巡检/发送 + 蜂鸣器
 */
CCM_FUNC void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        Sys_StateMachine_1ms();

        if (sys_state == SYS_RUN && (pwm_fault == FAULT_NONE))
        {
            dac_step_auto = PCMC_CalcStep(pcmc_mode, measure[ADC_CH_VIN], measure[ADC_CH_VCAP]);
        }

        PwrEst_Tick_1ms();                    /* 先更新损耗、可用功率与能量，再由 CAN 打包回传 */
        CanComm_Tick_1ms();
        /* 缓冲能量外环放在 CAN 巡检之后：先判定是否断联，在线时再由外环写 pwr_lim.p_set */
        BufLoop_Tick_1ms(can_comm.online, can_comm.p_set_cmd, can_comm.buf_energy_j, can_comm.buf_valid);
        Buzzer_Tick_1ms();
    }

    if (htim->Instance == TIM7)
    {
        /* 1 Hz 低频任务预留 */
    }
}

/* ---------------- HRTIM 硬件故障源记录（ADC AWD → EEV1~5 → FAULT1~5） ---------------- */
volatile uint32_t fault_src = HW_FLT_NONE;
void HAL_HRTIM_Fault1Callback(HRTIM_HandleTypeDef *h) { (void)h; fault_src |= HW_FLT_VIN;  }  /* V_IN 越限 */
void HAL_HRTIM_Fault2Callback(HRTIM_HandleTypeDef *h) { (void)h; fault_src |= HW_FLT_IBAT; }  /* I_BAT 越限 */
void HAL_HRTIM_Fault3Callback(HRTIM_HandleTypeDef *h) { (void)h; fault_src |= HW_FLT_IL;   }  /* I_L 越限 */
void HAL_HRTIM_Fault4Callback(HRTIM_HandleTypeDef *h) { (void)h; fault_src |= HW_FLT_VCAP; }  /* V_CAP 硬件过压（按 UID 动态设定） */
void HAL_HRTIM_Fault5Callback(HRTIM_HandleTypeDef *h) { (void)h; fault_src |= HW_FLT_ICAP; }  /* I_CAP 越限 */