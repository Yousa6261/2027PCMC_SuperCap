/**
 * @file    Board_Config.c
 * @brief   基于 STM32G474 96 位 UID 的多板卡 / 多电容组配置注册表实现
 *
 * 使用说明：
 *   1. 本文件是“唯一需要随板卡增加而编辑的文件”——焊出新板后只需在 board_table[] 末尾加一项；
 *   2. 严禁把未注册 UID 的默认回退改成 9S（24.3 V），必须固定使用低耐压的 CAP_PACK_7S3P25F，
 *      避免新板误插 7 串电容组时发生过压风险。
 */
#include "Board_Config.h"

/* ======================================================================
 *                      1. 两套标准电容组预设参数
 * ====================================================================== */
static const CapPack_t cap_pack_table[CAP_PACK_COUNT] =
{
    /* [CAP_PACK_7S3P25F] 7 串 3 并 × (2.7 V / 25 F)，等效 10.71 F，额定 18.9 V，24 V 下全程纯 Buck */
    [CAP_PACK_7S3P25F] = {
        .name        = "7S3P_25F_18.9V",
        .c_nom_f     = 10.71f,  /* 25 F × 3 / 7 */
        .v_target    = 18.6f,   /* 2.65 V/节，留足单体均衡余量 */
        .v_cap_max   = 18.8f,
        .v_ovp_trig  = 18.5f,
        .v_ovp_limit = 19.5f,
        .v_hw_ovp    = 18.9f,   /* 换算后 ADC2 AWD1 ≈ 2417 码 */
        .esr_ohm     = 0.10f,   /* 3 并 7 串估算 ~0.10 Ω，上电后做一次阶跃实测 ΔV/ΔI 可精修 */
        .v_start_min = 3.0f,
        .v_cutoff    = 5.0f,
        .v_low       = 8.0f,
        .i_cap_max   = 12.0f,   /* 7 串低压大功率需略大电流，且 3 并每节仅分担 4 A */
        .i_l_max     = 14.0f,   /* 纯 Buck 下 G = 1.0，I_L == I_CAP */
    },

    /* [CAP_PACK_9S60F] 9 串 1 并 × (2.7 V / 60 F)，等效 6.67 F（实测 ~7.8 F），额定 24.3 V */
    [CAP_PACK_9S60F] = {
        .name        = "9S1P_60F_24.3V",
        .c_nom_f     = 7.8f,    /* 标称 60 F / 9 = 6.67 F，实测约 7.8 F，取实测值 */
        .v_target    = 23.7f,   /* 2.63 V/节，满电留余量 */
        .v_cap_max   = 23.8f,
        .v_ovp_trig  = 24.0f,
        .v_ovp_limit = 25.5f,
        .v_hw_ovp    = 24.2f,   /* 换算后 ADC2 AWD1 ≈ 3097 码（与原 3100 码一致） */
        .esr_ohm     = 0.20f,   /* 实测 ~191 mΩ，取 0.20 Ω */
        .v_start_min = 3.0f,
        .v_cutoff    = 5.0f,
        .v_low       = 8.0f,
        .i_cap_max   = 12.0f,
        .i_l_max     = 14.0f,   /* BB 下 G ≈ 1.15，14 A 电感电流对应约 9.5 A / ~195 W 电容吐电 */
    },
};

/* ======================================================================
 *           2. 未注册新板的安全回退配置（强制 7S 低压 + 45 W 保守）
 * ====================================================================== */
static const BoardProfile_t board_fallback_profile =
{
    .uid              = { 0x00000000U, 0x00000000U, 0x00000000U },
    .name             = "UNREGISTERED_SAFE_7S",
    .cal              = {
        [ADC_CH_VIN]  = {  0.0077844f,   0.15454f },   /* V_IN  */
        [ADC_CH_IBAT] = { -0.0135568f,  27.662f   },   /* I_BAT（硬件反相） */
        [ADC_CH_IL]   = {  0.013581f,  -27.7126f  },   /* I_L   */
        [ADC_CH_ICAP] = { -0.013691f,   27.9615f  },   /* I_CAP（硬件反相） */
        [ADC_CH_VCAP] = {  0.0077844f,   0.08854f },   /* V_CAP */
    },
    .dac_zero_code    = 2041.5f,
    .i_bias_a         = 0.48f,
    .pack_id          = CAP_PACK_7S3P25F,   /* 安全回退必须用低耐压 7S，严禁改 9S */
    .can_rx_id        = 0x666U,
    .can_rx_id2       = 0x666U,
    .can_tx_id        = 0x233U,
    .can_tx_period_ms = 10U,                /* 默认 100 Hz */
    .p_set_fallback   = 45.0f,              /* CAN 断联保守 45 W */
    .i_in_max         = 4.0f,               /* 未标定新板台架保守限流 */
    .loss             = { .p_board_w = 0.0f, .valid = 0U },   /* 未标定：不做损耗补偿 */
};

/* ======================================================================
 *                 3. 已标定板卡注册表（按需在此追加新板）
 *
 *  如何录入当前这块板：
 *    1) 烧录上电后，在调试器 Watch 中查看 mcu_uid[0]、mcu_uid[1]、mcu_uid[2]（16 进制）；
 *    2) 把下面第 0 项的 .uid 替换为实测值，并核对 .pack_id、.can_* 与 .i_in_max；
 *    3) 焊出第 2、3 块板时，直接取消下面注释模板并填入对应 UID 与 cal[5]。
 * ====================================================================== */
static const BoardProfile_t board_table[] =
{
    /* -------- 板卡 #0：当前 test_v1 调试样板（已填入实测 cal[5]） -------- */
    {
        /* TODO: 上电后把调试器里读到的 mcu_uid[0..2] 填到下面三项（全 0 不会被误匹配） */
        .uid              = { 0x00300057U, 0x56315019U, 0x20353138U },
        .name             = "Board0_TestV1_9S",
        .cal              = {
            [ADC_CH_VIN]  = {  0.0077844f,   0.15454f },   /* V_IN  */
            [ADC_CH_IBAT] = { -0.0135568f,  27.662f   },   /* I_BAT（硬件反相） */
            [ADC_CH_IL]   = {  0.013581f,  -27.7126f  },   /* I_L   */
            [ADC_CH_ICAP] = { -0.013691f,   27.9615f  },   /* I_CAP（硬件反相） */
            [ADC_CH_VCAP] = {  0.0077844f,   0.08854f },   /* V_CAP */
        },
        .dac_zero_code    = 2041.5f,
        .i_bias_a         = 0.48f,
        .pack_id          = CAP_PACK_9S60F, /* 若接 7S3P 电容组改为 CAP_PACK_7S3P25F */
        .can_rx_id        = 0x666U,         /* 主控下发标准帧 ID */
        .can_rx_id2       = 0x666U,         /* 第 2 个接收 ID：与 can_rx_id 相同（0x1FF 与大疆电机控制帧冲突，已弃用） */
        .can_tx_id        = 0x233U,         /* 超电回传标准帧 ID */
        .can_tx_period_ms = 1U,            /* 回传周期 1 ms (1 kHz)；总线负载过高时可改 5U (200 Hz) 或 10U (100 Hz) */
        .p_set_fallback   = 45.0f,          /* CAN 断联保持最低安全功率 45 W */
        .i_in_max         = 12.5f,          /* 上车 6S 电池限流 12.5 A（台架 5 A 电源调试可先改 4.0f） */
        /* 损耗补偿系数（2026-12-03 板卡 #0 五份实测拟合定版，BB 二次项沿用同板 Buck 导通项防外推过冲） */
        .loss             = {
            .p_board_w = 0.5579f,
            .c = {
                [LOSS_CHG] = { [LOSS_BUCK] = { 0.8446f, -0.08415f, 0.016626f }, [LOSS_BB] = { 2.2063f, -0.00780f, 0.016600f } },
                [LOSS_DIS] = { [LOSS_BUCK] = { 0.9434f,  0.28784f, 0.036011f }, [LOSS_BB] = { 2.6443f,  0.23442f, 0.036000f } },
            },
            .valid = 1U,
        },
    },
  
    /* -------- 新板规范模板（焊出新板后复制一份放开注释并填真实 UID / cal[5]） --------
    {
        .uid              = { 0x12345678U, 0x9ABCDEF0U, 0x11223344U },
        .name             = "Board1_Infantry_7S",
        .cal              = {
            {  0.0077844f,   0.15454f },
            { -0.0135568f,  27.662f   },
            {  0.013581f,  -27.7126f  },
            { -0.013691f,   27.9615f  },
            {  0.0077844f,   0.08854f },
        },
        .dac_zero_code    = 2041.5f,
        .i_bias_a         = 0.48f,
        .pack_id          = CAP_PACK_7S3P25F,
        .can_rx_id        = 0x666U,
        .can_rx_id2       = 0x666U,
        .can_tx_id        = 0x233U,
        .can_tx_period_ms = 1U,             // 例如步兵需 1 kHz 回传则填 1U
        .p_set_fallback   = 45.0f,
        .i_in_max         = 12.0f,
        .loss             = { .p_board_w = 0.0f, .valid = 0U },
    },
    */
};

/* ======================================================================
 *                      4. 运行期观测变量与初始化实现
 * ====================================================================== */
volatile uint32_t     mcu_uid[3]        = { 0U, 0U, 0U };
volatile uint8_t      board_uid_matched = 0U;
volatile uint8_t      board_index       = 0xFFU;
const BoardProfile_t *board_cfg         = &board_fallback_profile;
const CapPack_t      *cap_pack          = &cap_pack_table[CAP_PACK_7S3P25F];

/**
 * @brief  读取 STM32G474 96 位芯片唯一 ID，并在 board_table[] 中匹配本板配置
 * @note   全 0 UID 视为未填写占位符，绝不会被误匹配。
 */
void BoardCfg_Init(void)
{
    uint32_t w0 = HAL_GetUIDw0();
    uint32_t w1 = HAL_GetUIDw1();
    uint32_t w2 = HAL_GetUIDw2();

    mcu_uid[0] = w0;
    mcu_uid[1] = w1;
    mcu_uid[2] = w2;

    board_uid_matched = 0U;
    board_index       = 0xFFU;
    board_cfg         = &board_fallback_profile;
    cap_pack          = &cap_pack_table[CAP_PACK_7S3P25F];

    const uint32_t count = (uint32_t)(sizeof(board_table) / sizeof(board_table[0]));
    for (uint32_t i = 0U; i < count; i++)
    {
        /* 跳过全 0 占位项 */
        if ((board_table[i].uid[0] | board_table[i].uid[1] | board_table[i].uid[2]) == 0U)
        {
            continue;
        }
        if ((board_table[i].uid[0] == w0) &&
            (board_table[i].uid[1] == w1) &&
            (board_table[i].uid[2] == w2))
        {
            board_cfg         = &board_table[i];
            board_index       = (uint8_t)i;
            board_uid_matched = 1U;
            CapPackId_t pid   = board_table[i].pack_id;
            if (pid >= CAP_PACK_COUNT) pid = CAP_PACK_7S3P25F;
            cap_pack          = &cap_pack_table[pid];
            break;
        }
    }
}

/**
 * @brief  按当前板卡 V_CAP 标定系数 cal[4]，将电容组硬件过压阈值 (V) 换算为 ADC2 AWD1 12 位码值
 * @return 合法 12 位阈值码值（1000 ~ 3900），可直接写入 ADC2 AWD1 HighThreshold
 */
uint32_t BoardCfg_CalcVcapAwdCode(void)
{
    float k = board_cfg->cal[ADC_CH_VCAP].k;
    float b = board_cfg->cal[ADC_CH_VCAP].b;
    if (k < 1e-5f) return 2420U;   /* 防止异常系数除零，回退 7S 安全码值 */

    float raw = (cap_pack->v_hw_ovp - b) / k + 0.5f;
    if (raw < 1000.0f) raw = 1000.0f;
    if (raw > 3900.0f) raw = 3900.0f;
    return (uint32_t)raw;
}
