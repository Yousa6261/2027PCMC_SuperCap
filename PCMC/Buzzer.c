/**
 * @file    Buzzer.c
 * @brief   无源蜂鸣器非阻塞分级音效状态机实现（TIM3_CH1 / PB4，由 TIM6 1 kHz 驱动）
 *
 * 设计要点：
 *   1. Buzzer_Play() 仅写入待播请求，完全无锁且不访问寄存器，可在任意上下文安全调用；
 *   2. TIM3 寄存器写操作与音符计时全部集中在 TIM6 1 ms 回调中完成，平时仅做计数器递减
 *      （< 0.3 µs），不阻塞主循环，也不侵入 68 kHz 核心控制中断；
 *   3. 表驱动分级描述（音符序列 + 优先级 + 最低告警音量）：
 *        - 致命锁死（4） > 可恢复保护（3） > 运行提醒（2） > 日常提示（1）
 *        - 致命/保护告警自动抬高占空比至 25%~50%，即使台架默认音量为 10% 也足够醒目；
 *        - 致命锁死状态（短路 / 断连 / 硬故障锁死 / UID 未注册）自动周期复报，防止漏听。
 */
#include "Buzzer.h"
#include "Board_Config.h"
#include "Can_Comm.h"
#include "Cap_Protect.h"
#include "Power_Function.h"
#include "User_Task.h"
#include "tim.h"

/* 单音符描述：freq_hz = 0 表示休止符；duration_ms = 0 表示序列结束 */
typedef struct {
    uint16_t freq_hz;
    uint16_t duration_ms;
} Buzzer_Note_t;

/* 单条音效完整属性：音符序列 + 抢占优先级 + 最低音量占空比下限（0 = 跟随 buzzer_vol_pct） */
typedef struct {
    const Buzzer_Note_t *seq;
    Buzzer_Prio_t        prio;
    uint8_t              min_vol_pct;
} Buzzer_Desc_t;

/* ======================================================================
 *                 1. 预设音效序列（1.5 ~ 4.4 kHz 高灵敏度频段）
 * ====================================================================== */

/* ---- 四级：日常提示音 ---- */
static const Buzzer_Note_t seq_boot[] = {
    { 2616U,  70U },
    { 3296U,  70U },
    { 3920U, 110U },
    {    0U,   0U }
};

static const Buzzer_Note_t seq_charge[] = {
    { 2700U,  60U },
    {    0U,  40U },
    { 3600U,  80U },
    {    0U,   0U }
};

static const Buzzer_Note_t seq_discharge[] = {
    { 3600U,  60U },
    {    0U,  40U },
    { 2700U,  80U },
    {    0U,   0U }
};

/* ---- 三级：运行提醒 ---- */
/* 故障自动恢复：轻快双升音“哔-哩↗” */
static const Buzzer_Note_t seq_recover[] = {
    { 2800U,  55U },
    {    0U,  30U },
    { 4000U,  95U },
    {    0U,   0U }
};

/* 电容低电量 (< 15%)：慢速清脆中音双滴“叮——叮” */
static const Buzzer_Note_t seq_low_soc[] = {
    { 2900U,  70U },
    {    0U, 140U },
    { 2900U,  70U },
    {    0U,   0U }
};

/* 裁判缓冲能量告急 (< 15 J)：极速短促双击“嗒嗒” */
static const Buzzer_Note_t seq_buf_low[] = {
    { 3600U,  35U },
    {    0U,  40U },
    { 3600U,  35U },
    {    0U,   0U }
};

/* CAN 断联 (1 → 0)：独特 V 型高低高三短音“滴-嘟-滴” */
static const Buzzer_Note_t seq_can_lost[] = {
    { 3200U,  65U },
    {    0U,  45U },
    { 2000U,  65U },
    {    0U,  45U },
    { 3200U,  65U },
    {    0U,   0U }
};

/* ---- 二级：可恢复保护 ---- */
/* 电容低压禁启 (fault == 3)：低沉双音拒绝“哒-咚” */
static const Buzzer_Note_t seq_deny[] = {
    { 2400U,  90U },
    {    0U,  50U },
    { 1600U, 180U },
    {    0U,   0U }
};

/* 输入母线欠压 / 裁判断电 (fault == 4)：明显三阶梯掉电音“噔-咚-咚↘” */
static const Buzzer_Note_t seq_vin_uv[] = {
    { 3300U,  90U },
    {    0U,  30U },
    { 2400U,  90U },
    {    0U,  30U },
    { 1500U, 220U },
    {    0U,   0U }
};

/* 硬件故障瞬时重试 (fault == 1 等待)：两声长高音“嘀——嘀——” */
static const Buzzer_Note_t seq_hw_warn[] = {
    { 4000U, 220U },
    {    0U,  90U },
    { 4000U, 220U },
    {    0U,   0U }
};

/* 输入母线过压 (fault == 5)：两连急速上冲尖啸“嗖↗-嗖↗” */
static const Buzzer_Note_t seq_vin_ov[] = {
    { 2200U,  55U },
    { 3200U,  55U },
    { 4400U,  65U },
    {    0U,  70U },
    { 2200U,  55U },
    { 3200U,  55U },
    { 4400U,  65U },
    {    0U,   0U }
};

/* ---- 一级：致命锁死 ---- */
/* 自检未过锁死 (FAULT_UID_UNREG / FAULT_ZERO_OFFSET)：低沉三平音“嘟-嘟-嘟” */
static const Buzzer_Note_t seq_self_lock[] = {
    { 1600U, 140U },
    {    0U, 100U },
    { 1600U, 140U },
    {    0U, 100U },
    { 1600U, 140U },
    {    0U,   0U }
};

/* 硬件过流/过压超次锁死 (fault == 1 锁死)：三声长高音急报“嘀——嘀——嘀——” */
static const Buzzer_Note_t seq_hw_lock[] = {
    { 4000U, 220U },
    {    0U,  90U },
    { 4000U, 220U },
    {    0U,  90U },
    { 4000U, 220U },
    {    0U,   0U }
};

/* 电容组断连 (fault == 6)：三短一长“滴-滴-滴，嘟——” */
static const Buzzer_Note_t seq_cap_disc[] = {
    { 3800U,  55U },
    {    0U,  45U },
    { 3800U,  55U },
    {    0U,  45U },
    { 3800U,  55U },
    {    0U, 110U },
    { 2200U, 320U },
    {    0U,   0U }
};

/* 电容侧短路 (fault == 2)：高-低无缝双音警笛“呜哇呜哇呜哇” */
static const Buzzer_Note_t seq_cap_short[] = {
    { 4200U,  90U },
    { 2600U,  90U },
    { 4200U,  90U },
    { 2600U,  90U },
    { 4200U,  90U },
    { 2600U,  90U },
    {    0U,   0U }
};

/* 音效属性表（下标严格对应 Buzzer_Tone_t） */
static const Buzzer_Desc_t buzzer_desc[BUZZ_TONE_COUNT] = {
    [BUZZ_NONE]      = { NULL,          BUZZ_PRIO_NONE,    0U },
    /* 四级：日常提示音（跟随 buzzer_vol_pct） */
    [BUZZ_BOOT]      = { seq_boot,      BUZZ_PRIO_INFO,    0U },
    [BUZZ_CHARGE]    = { seq_charge,    BUZZ_PRIO_INFO,    0U },
    [BUZZ_DISCHARGE] = { seq_discharge, BUZZ_PRIO_INFO,    0U },
    /* 三级：运行提醒 */
    [BUZZ_RECOVER]   = { seq_recover,   BUZZ_PRIO_NOTICE, 20U },
    [BUZZ_LOW_SOC]   = { seq_low_soc,   BUZZ_PRIO_NOTICE, 25U },
    [BUZZ_BUF_LOW]   = { seq_buf_low,   BUZZ_PRIO_NOTICE, 30U },
    [BUZZ_CAN_LOST]  = { seq_can_lost,  BUZZ_PRIO_NOTICE, 30U },
    /* 二级：可恢复保护 */
    [BUZZ_DENY]      = { seq_deny,      BUZZ_PRIO_WARN,   25U },
    [BUZZ_VIN_UV]    = { seq_vin_uv,    BUZZ_PRIO_WARN,   30U },
    [BUZZ_HW_WARN]   = { seq_hw_warn,   BUZZ_PRIO_WARN,   40U },
    [BUZZ_VIN_OV]    = { seq_vin_ov,    BUZZ_PRIO_WARN,   45U },
    /* 一级：致命锁死 */
    [BUZZ_SELF_LOCK] = { seq_self_lock, BUZZ_PRIO_FATAL,  30U },
    [BUZZ_HW_LOCK]   = { seq_hw_lock,   BUZZ_PRIO_FATAL,  50U },
    [BUZZ_CAP_DISC]  = { seq_cap_disc,  BUZZ_PRIO_FATAL,  50U },
    [BUZZ_CAP_SHORT] = { seq_cap_short, BUZZ_PRIO_FATAL,  50U }
};

/* ======================================================================
 *                      2. 对外可观测/可控状态与内部状态机
 * ====================================================================== */

volatile uint8_t           buzzer_en          = 1U;
volatile uint8_t           buzzer_vol_pct     = BUZZER_VOL_PCT_DEFAULT;
volatile uint8_t           buzzer_pwr_tone_en = BUZZER_PWR_TONE_EN_DEFAULT;
volatile uint8_t           buzzer_test_tone   = 0U;
volatile Buzzer_PwrState_t buzzer_pwr_state   = BUZZ_PWR_IDLE;

/* 播放状态机 */
static volatile Buzzer_Tone_t pending_tone = BUZZ_NONE;
static const Buzzer_Note_t   *cur_seq      = NULL;
static uint8_t                cur_idx      = 0U;
static Buzzer_Prio_t          cur_prio     = BUZZ_PRIO_NONE;
static uint8_t                cur_min_vol  = 0U;
static uint16_t               note_rem_ms  = 0U;

/* 系统状态边沿监测 */
static SysFault_t        last_fault           = FAULT_NONE;
static SysState_t        last_sys_state       = SYS_INIT;
static uint8_t           had_fault_to_recover = 0U;
static uint16_t          fault_rep_ms         = 0U;

static uint8_t           can_ever_online      = 0U;
static uint8_t           last_can_online      = 0U;

static uint8_t           low_soc_armed        = 0U;
static uint16_t          low_soc_cnt_ms       = 0U;

static uint8_t           buf_low_armed        = 0U;
static uint16_t          buf_low_cnt_ms       = 0U;

static Buzzer_PwrState_t cand_state           = BUZZ_PWR_IDLE;
static uint16_t          cand_cnt_ms          = 0U;

static Buzzer_Prio_t Buzzer_GetPrio(Buzzer_Tone_t tone)
{
    if (tone >= BUZZ_TONE_COUNT) return BUZZ_PRIO_NONE;
    return buzzer_desc[tone].prio;
}

/* 故障码 + 状态机 → 对应告警音效 */
static Buzzer_Tone_t Buzzer_FaultToTone(SysFault_t flt, SysState_t st)
{
    switch (flt)
    {
        case FAULT_HW_HRTIM:    return (st == SYS_FAULT_LOCK) ? BUZZ_HW_LOCK : BUZZ_HW_WARN;
        case FAULT_CAP_SHORT:   return BUZZ_CAP_SHORT;
        case FAULT_CAP_LOW_V:   return BUZZ_DENY;
        case FAULT_VIN_UV:      return BUZZ_VIN_UV;
        case FAULT_VIN_OV:      return BUZZ_VIN_OV;
        case FAULT_CAP_DISC:    return BUZZ_CAP_DISC;
        case FAULT_UID_UNREG:
        case FAULT_ZERO_OFFSET: return BUZZ_SELF_LOCK;
        case FAULT_NONE:
        default:                return BUZZ_NONE;
    }
}

/* 仅锁死态需要周期复报，返回播完后的静音等待时间 (ms)；0 表示仅报一次 */
static uint16_t Buzzer_FaultRepeatMs(SysFault_t flt, SysState_t st)
{
    if (st != SYS_FAULT_LOCK) return 0U;
    switch (flt)
    {
        case FAULT_UID_UNREG:
        case FAULT_ZERO_OFFSET: return BUZZER_SELF_REPEAT_MS;
        case FAULT_HW_HRTIM:
        case FAULT_CAP_SHORT:
        case FAULT_CAP_DISC:    return BUZZER_LOCK_REPEAT_MS;
        case FAULT_NONE:
        case FAULT_CAP_LOW_V:
        case FAULT_VIN_UV:
        case FAULT_VIN_OV:
        default:                return 0U;
    }
}

/**
 * @brief  底层设置 TIM3_CH1 频率与音量占空比（freq_hz == 0 或静音时拉低输出）
 */
static void Buzzer_ApplyHw(uint16_t freq_hz, uint8_t min_vol_pct)
{
    if (!buzzer_en || freq_hz == 0U)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
        return;
    }

    uint8_t vol = buzzer_vol_pct;
    if (vol < min_vol_pct) vol = min_vol_pct;
    if (vol == 0U)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
        return;
    }
    if (vol > 50U) vol = 50U;

    /* 限幅至 200~10000 Hz，确保 1 MHz 下 ARR ∈ [99, 4999] 不溢出 16 位寄存器 */
    if (freq_hz < 200U)   freq_hz = 200U;
    if (freq_hz > 10000U) freq_hz = 10000U;

    uint32_t period = BUZZER_TIM_CLK_HZ / (uint32_t)freq_hz;
    uint32_t arr    = (period > 1U) ? (period - 1U) : 1U;
    uint32_t ccr    = (period * (uint32_t)vol) / 100U;
    if (ccr == 0U) ccr = 1U;

    __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);
}

/* ======================================================================
 *                   3. 1 ms 系统状态与运行预警监测
 * ====================================================================== */

static void Buzzer_MonitorState(void)
{
    const SysFault_t flt    = pwm_fault;
    const SysState_t st     = sys_state;
    const uint8_t    online = can_comm.online;

    /* ---- 1. 故障码 / 锁死状态监测（一、二级最高优先级） ---- */
    if ((flt != last_fault) || ((flt != FAULT_NONE) && (st != last_sys_state)))
    {
        Buzzer_Tone_t flt_tone = Buzzer_FaultToTone(flt, st);
        if (flt_tone != BUZZ_NONE)
        {
            Buzzer_Play(flt_tone);
            fault_rep_ms = 0U;
        }
    }
    else if (flt != FAULT_NONE)
    {
        uint16_t rep_ms = Buzzer_FaultRepeatMs(flt, st);
        if ((rep_ms > 0U) && (cur_seq == NULL))
        {
            if (++fault_rep_ms >= rep_ms)
            {
                fault_rep_ms = 0U;
                Buzzer_Play(Buzzer_FaultToTone(flt, st));
            }
        }
    }

    /* ---- 2. 故障自动恢复监测（经 SYS_SELF_CHECK → SYS_PRE_START 回到 SYS_RUN 时报一声） ---- */
    if (st == SYS_FAULT_WAIT || st == SYS_FAULT_LOCK)
    {
        had_fault_to_recover = 1U;
    }
    else if (st == SYS_INIT)
    {
        had_fault_to_recover = 0U;
    }
    else if ((st == SYS_RUN) && (last_sys_state != SYS_RUN) && had_fault_to_recover)
    {
        had_fault_to_recover = 0U;
        Buzzer_Play(BUZZ_RECOVER);
    }

    last_fault     = flt;
    last_sys_state = st;

    /* ---- 3. CAN 断联监测（仅在曾连通后再掉线且当前无停机故障时触发，避免台架误报） ---- */
    if (online)
    {
        can_ever_online = 1U;
    }
    else if (can_ever_online && last_can_online && (flt == FAULT_NONE))
    {
        Buzzer_Play(BUZZ_CAN_LOST);
    }
    last_can_online = online;

    /* ---- 4. 未发波或处于故障态时，复位运行期提醒与充放电状态机 ---- */
    if (!pwm_enabled || (flt != FAULT_NONE))
    {
        low_soc_cnt_ms   = 0U;
        buf_low_cnt_ms   = 0U;
        buzzer_pwr_state = BUZZ_PWR_IDLE;
        cand_state       = BUZZ_PWR_IDLE;
        cand_cnt_ms      = 0U;
        return;
    }

    /* ---- 5. 电容低电量预警（SOC < 15% 持续 200 ms，充回 > 25% 重新武装） ---- */
    if (cap_guard_en)
    {
        float v_min  = cap_pack->v_cutoff;
        float v_max  = cap_pack->v_target;
        float v_min2 = v_min * v_min;
        float span2  = v_max * v_max - v_min2;
        if (span2 >= 1.0f)
        {
            float v_ocv  = cap_st.v_ocv;
            float v_ocv2 = v_ocv * v_ocv;
            float th_on2  = v_min2 + (BUZZER_LOW_SOC_ON_PCT  * 0.01f) * span2;
            float th_off2 = v_min2 + (BUZZER_LOW_SOC_OFF_PCT * 0.01f) * span2;

            if (v_ocv2 >= th_off2)
            {
                low_soc_armed  = 1U;
                low_soc_cnt_ms = 0U;
            }
            else if (low_soc_armed && (v_ocv2 < th_on2))
            {
                if (++low_soc_cnt_ms >= BUZZER_LOW_SOC_DEBOUNCE_MS)
                {
                    low_soc_armed  = 0U;
                    low_soc_cnt_ms = 0U;
                    Buzzer_Play(BUZZ_LOW_SOC);
                }
            }
            else
            {
                low_soc_cnt_ms = 0U;
            }
        }
    }
    else
    {
        low_soc_armed  = 0U;
        low_soc_cnt_ms = 0U;
    }

    /* ---- 6. 裁判缓冲能量告急预警（Z < 15 J 持续 50 ms，回升 > 25 J 重新武装） ---- */
    if (online && can_comm.buf_valid)
    {
        float z = can_comm.buf_energy_j;
        if (z >= BUZZER_BUF_LOW_OFF_J)
        {
            buf_low_armed  = 1U;
            buf_low_cnt_ms = 0U;
        }
        else if (buf_low_armed && (z < BUZZER_BUF_LOW_ON_J))
        {
            if (++buf_low_cnt_ms >= BUZZER_BUF_DEBOUNCE_MS)
            {
                buf_low_armed  = 0U;
                buf_low_cnt_ms = 0U;
                Buzzer_Play(BUZZ_BUF_LOW);
            }
        }
        else
        {
            buf_low_cnt_ms = 0U;
        }
    }
    else
    {
        buf_low_armed  = 0U;
        buf_low_cnt_ms = 0U;
    }

    /* ---- 7. 带迟滞 + 消抖的充/放电切换判定（依据 measure[ADC_CH_ICAP]，充电为正、放电为负） ---- */
    float             icap    = measure[ADC_CH_ICAP];
    Buzzer_PwrState_t want    = buzzer_pwr_state;
    uint16_t          need_ms = BUZZER_STATE_DEBOUNCE_MS;

    if (icap > BUZZER_I_CHG_ON)
    {
        want    = BUZZ_PWR_CHARGE;
        need_ms = BUZZER_STATE_DEBOUNCE_MS;
    }
    else if (icap < BUZZER_I_DIS_ON)
    {
        want    = BUZZ_PWR_DISCHARGE;
        need_ms = BUZZER_STATE_DEBOUNCE_MS;
    }
    else if ((icap > -BUZZER_I_IDLE_TH) && (icap < BUZZER_I_IDLE_TH))
    {
        want    = BUZZ_PWR_IDLE;
        need_ms = BUZZER_IDLE_DEBOUNCE_MS;
    }
    else
    {
        /* 落在迟滞死区（0.2~0.5 A）内：保持原状态并清零切换计数 */
        cand_cnt_ms = 0U;
        return;
    }

    if (want == buzzer_pwr_state)
    {
        cand_cnt_ms = 0U;
        return;
    }

    if (want != cand_state)
    {
        cand_state  = want;
        cand_cnt_ms = 1U;
        return;
    }

    if (++cand_cnt_ms >= need_ms)
    {
        buzzer_pwr_state = want;
        cand_cnt_ms      = 0U;
        if (buzzer_pwr_tone_en)
        {
            if (want == BUZZ_PWR_CHARGE)
            {
                Buzzer_Play(BUZZ_CHARGE);
            }
            else if (want == BUZZ_PWR_DISCHARGE)
            {
                Buzzer_Play(BUZZ_DISCHARGE);
            }
        }
    }
}

/* ======================================================================
 *                           4. 对外接口函数
 * ====================================================================== */

/**
 * @brief  初始化蜂鸣器 PWM（开启 TIM3_CH1 输出并静音，随后请求播放上电音效）
 * @note   建议在 PowerControl_Init() 启动 TIM6 中断之前调用。
 */
void Buzzer_Init(void)
{
    cur_seq              = NULL;
    cur_idx              = 0U;
    cur_prio             = BUZZ_PRIO_NONE;
    cur_min_vol          = 0U;
    note_rem_ms          = 0U;
    pending_tone         = BUZZ_NONE;
    buzzer_test_tone     = 0U;

    last_fault           = pwm_fault;
    last_sys_state       = sys_state;
    had_fault_to_recover = 0U;
    fault_rep_ms         = 0U;

    can_ever_online      = 0U;
    last_can_online      = 0U;
    low_soc_armed        = 0U;
    low_soc_cnt_ms       = 0U;
    buf_low_armed        = 0U;
    buf_low_cnt_ms       = 0U;

    buzzer_pwr_state     = BUZZ_PWR_IDLE;
    cand_state           = BUZZ_PWR_IDLE;
    cand_cnt_ms          = 0U;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

    Buzzer_Play(BUZZ_BOOT);
}

/**
 * @brief  请求播放指定音效（非阻塞、无锁；高优先级可覆盖低优先级请求）
 */
void Buzzer_Play(Buzzer_Tone_t tone)
{
    Buzzer_Prio_t prio = Buzzer_GetPrio(tone);
    if (prio == BUZZ_PRIO_NONE) return;

    if (prio >= Buzzer_GetPrio(pending_tone))
    {
        pending_tone = tone;
    }
}

/**
 * @brief  立即停止发声并清空播放队列
 */
void Buzzer_Stop(void)
{
    pending_tone = BUZZ_NONE;
    cur_seq      = NULL;
    cur_idx      = 0U;
    cur_prio     = BUZZ_PRIO_NONE;
    cur_min_vol  = 0U;
    note_rem_ms  = 0U;
    Buzzer_ApplyHw(0U, 0U);
}

/**
 * @brief  1 ms 节拍驱动（在 TIM6 1 kHz 回调中调用）
 */
void Buzzer_Tick_1ms(void)
{
    /* 0. 调试器在线试听：写入 1..15 立刻切入对应音效并清零 */
    uint8_t test_id = buzzer_test_tone;
    if (test_id != 0U)
    {
        buzzer_test_tone = 0U;
        if (test_id < (uint8_t)BUZZ_TONE_COUNT)
        {
            Buzzer_Stop();
            pending_tone = (Buzzer_Tone_t)test_id;
        }
    }

    /* 1. 刷新故障、恢复、CAN 断联、低电量、缓冲能量与充放电监测 */
    Buzzer_MonitorState();

    /* 2. 处理待播请求：新音效优先级 >= 当前播放优先级时立刻切入 */
    Buzzer_Tone_t req = pending_tone;
    if (req != BUZZ_NONE)
    {
        pending_tone = BUZZ_NONE;
        if (req < BUZZ_TONE_COUNT)
        {
            const Buzzer_Desc_t *d = &buzzer_desc[req];
            if ((d->seq != NULL) && (d->seq[0].duration_ms > 0U) &&
                ((cur_seq == NULL) || (d->prio >= cur_prio)))
            {
                cur_seq     = d->seq;
                cur_idx     = 0U;
                cur_prio    = d->prio;
                cur_min_vol = d->min_vol_pct;
                note_rem_ms = d->seq[0].duration_ms;
                Buzzer_ApplyHw(d->seq[0].freq_hz, cur_min_vol);
                return;
            }
        }
    }

    /* 3. 若在线关掉蜂鸣器总开关，拉低输出并照常推进倒计时，避免队列卡住 */
    if (!buzzer_en)
    {
        Buzzer_ApplyHw(0U, 0U);
    }

    /* 4. 推进当前音符倒计时 */
    if (cur_seq == NULL) return;

    if (note_rem_ms > 1U)
    {
        note_rem_ms--;
        return;
    }

    /* 5. 切换下一个音符；遇到 duration_ms == 0 则结束静音 */
    cur_idx++;
    if (cur_seq[cur_idx].duration_ms == 0U)
    {
        cur_seq     = NULL;
        cur_idx     = 0U;
        cur_prio    = BUZZ_PRIO_NONE;
        cur_min_vol = 0U;
        note_rem_ms = 0U;
        Buzzer_ApplyHw(0U, 0U);
    }
    else
    {
        note_rem_ms = cur_seq[cur_idx].duration_ms;
        Buzzer_ApplyHw(cur_seq[cur_idx].freq_hz, cur_min_vol);
    }
}
