/**
 * @file    Can_Comm.c
 * @brief   超电 FDCAN2 通信实现（协议 v1.1，格式说明见 Can_Comm.h 与 Doc/超电CAN通信协议手册.md）
 *
 * v1.1 相对 v1.0：回传帧重排，P_Chassis 扣除变换器损耗，SOC% 换成母线侧可用能量 E (J)，
 *                 P_avail 改为母线侧口径（含 ESR 压降与放电损耗），P_set 压缩为 1 字节。
 *                 CAN_PROTO_V11 = 0 可切回 v1.0 帧格式（数值仍用新算法）。
 *
 * v1.0 相对上一版的改动：
 *   1. 只接受 DLC = 8 的标准数据帧，其余丢弃（防止短帧把随机字节当数据解析）
 *   2. 清故障命令改为边沿触发（防止主控持续发 3 时锁死故障被每毫秒清一次）
 *   3. 缓冲能量 Z 支持 0xFFFF 无效标记
 *   4. 不再直接写 pwr_lim.p_set：CAN 在线时由 Buffer_Loop 统一计算并写入，断联时由本文件回落保底值
 *   5. 回传帧改为：底盘功率（0.1 W，周期平均）、SOC、状态字、可补功率、生效功率上限
 */
#include "Can_Comm.h"
#include "Board_Config.h"
#include "Power_Function.h"   /* Sampling、pcmc_mode、PCMC_Gain、ADC_TakeChassisAvg */
#include "Power_Limit.h"      /* pwr_lim */
#include "Cap_Protect.h"      /* cap_st */
#include "User_Task.h"        /* pwm_fault、pwm_enabled、sys_state、I_max、clampf */
#include "Pwr_Est.h"          /* pwr_est、PwrEst_TakeLossAvg */
#include "fdcan.h"

volatile CanComm_t can_comm = {
    45.0f, 0.0f, CAN_CTRL_NORMAL, 0U, 0U, CAN_TIMEOUT_MS, 0U, 0U, 0U, 0U, { 0U }, 0U, 0U
};

static uint16_t tx_div_ms     = 0U;
static uint16_t busoff_div_ms = 0U;
/* 清故障边沿检测：记录上一帧的 Byte[2]。初值设为 3，上电/重连后第一帧就是 3 时不触发 */
static uint8_t  last_cmd_raw  = (uint8_t)CAN_CTRL_CLEAR_FAULT;

/* ======================================================================
 *                         1. 协议解包 / 打包
 * ====================================================================== */

/* 浮点功率 → int16，0.1 W/LSB，四舍五入并限幅到 ±3276.7 W */
static int16_t CanComm_ToI16x10(float w)
{
    float x = clampf(w, -3276.7f, 3276.7f) * 10.0f;
    return (int16_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

/* 浮点功率 → uint16，0.1 W/LSB，四舍五入并限幅到 0 ~ 6553.4 W */
static uint16_t CanComm_ToU16x10(float w)
{
    float x = clampf(w, 0.0f, 6553.4f) * 10.0f;
    return (uint16_t)(x + 0.5f);
}

/**
 * @brief  解析主控下发的 0x666 帧（在 FDCAN2 RX FIFO0 中断里调用，调用前已确认 DLC = 8）
 */
static void CanComm_UnpackRx(uint32_t std_id, const uint8_t data[8])
{
    if ((std_id != board_cfg->can_rx_id) && (std_id != board_cfg->can_rx_id2))
    {
        return;
    }

    for (uint32_t i = 0U; i < 8U; i++)
    {
        can_comm.last_rx[i] = data[i];
    }

    /* Byte[0..1]：上限功率 Pl（0.01 W/LSB，小端），限幅 20~150 W */
    uint16_t raw_p = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
    float    p_cmd = clampf((float)raw_p * 0.01f, CAN_P_SET_MIN_W, CAN_P_SET_MAX_W);

    /* Byte[2]：控制命令。清故障只在“非 3 → 3”的边沿置一次请求 */
    uint8_t mode_raw = data[2];
    if (mode_raw == (uint8_t)CAN_CTRL_CLEAR_FAULT)
    {
        if (last_cmd_raw != (uint8_t)CAN_CTRL_CLEAR_FAULT)
        {
            can_comm.clear_flt_req = 1U;
        }
        can_comm.ctrl_mode = CAN_CTRL_NORMAL;
    }
    else if (mode_raw <= (uint8_t)CAN_CTRL_CHARGE_ONLY)
    {
        can_comm.ctrl_mode = (CanCtrlMode_t)mode_raw;
    }
    else
    {
        can_comm.ctrl_mode = CAN_CTRL_NORMAL;   /* 未定义的命令按正常运行处理 */
    }
    last_cmd_raw = mode_raw;

    /* Byte[3..4]：缓冲能量 Z（0.01 J/LSB，小端），0xFFFF 表示无效 */
    uint16_t raw_buf = (uint16_t)data[3] | ((uint16_t)data[4] << 8U);
    if (raw_buf == CAN_Z_INVALID)
    {
        can_comm.buf_valid = 0U;
    }
    else
    {
        can_comm.buf_energy_j = (float)raw_buf * 0.01f;
        can_comm.buf_valid    = 1U;
    }

    can_comm.p_set_cmd  = p_cmd;
    can_comm.offline_ms = 0U;
    can_comm.online     = 1U;
    can_comm.rx_cnt++;

    /* 功率上限 pwr_lim.p_set 不在这里写：CAN 在线时由 Buffer_Loop 每毫秒统一计算写入
     * 放电使能随控制命令切换（同为 NVIC (1,0)，直接写无并发问题）；待机命令不改 dis_en */
    if (can_comm.ctrl_mode == CAN_CTRL_CHARGE_ONLY)
    {
        pwr_lim.dis_en = 0U;
    }
    else if (can_comm.ctrl_mode == CAN_CTRL_NORMAL)
    {
        pwr_lim.dis_en = 1U;
    }
}

/**
 * @brief  电容剩余可用能量百分比 SOC（0~100 %），按 E ∝ V_OCV²：v_cutoff → 0 %，v_target → 100 %
 * @note   仅 v1.0 帧格式使用；v1.1 改为回传母线侧可用能量 E (J)
 */
#if !CAN_PROTO_V11
static uint8_t CanComm_CalcSocPct(void)
{
    float v_ocv = cap_st.v_ocv;
    float v_min = cap_pack->v_cutoff;
    float v_max = cap_pack->v_target;
    float denom = v_max * v_max - v_min * v_min;
    if (denom < 1.0f) return 0U;

    float pct = clampf((v_ocv * v_ocv - v_min * v_min) * (100.0f / denom), 0.0f, 100.0f);
    return (uint8_t)(pct + 0.5f);
}
#endif

/**
 * @brief  打包并发送 0x233 回传帧（非阻塞，发送队列满时跳过本拍并计数）
 *         P_Chassis = 周期平均 (P_In − P_Cap) − 周期平均损耗估计（未标定时损耗为 0）
 *         P_avail / E 由 Pwr_Est 模块计算（母线侧口径）
 */
static void CanComm_SendTelemetry(void)
{
    /* 无论能否发送都先取走平均值，保证每帧的平均窗口就是一个发送周期 */
    float p_raw  = ADC_TakeChassisAvg();
    float p_loss = PwrEst_TakeLossAvg();

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0U)
    {
        can_comm.tx_err_cnt++;
        return;
    }

    int16_t  pch_c   = CanComm_ToI16x10(p_raw - p_loss);
    uint16_t avail_c = CanComm_ToU16x10(pwr_est.p_avail_w);

    uint8_t status = (uint8_t)((uint8_t)pwm_fault & (uint8_t)CAN_ST_FAULT_MASK);
    if (pwm_enabled)                          status |= (uint8_t)CAN_ST_RUNNING;
    if (can_comm.online)                      status |= (uint8_t)CAN_ST_ONLINE;
    if (board_uid_matched)                    status |= (uint8_t)CAN_ST_UID_OK;
    if (board_cfg->pack_id == CAP_PACK_9S60F) status |= (uint8_t)CAN_ST_PACK_9S;

    uint8_t tx_buf[8];
#if CAN_PROTO_V11
    /* v1.1：[0..1] P_Chassis | [2] 状态字 | [3..4] 母线侧的P_avail | [5..6]母线侧可用能量 E 0.1 J | [7] P_set (20 W + 0.5 W/LSB) */
    uint16_t e_c    = CanComm_ToU16x10(pwr_est.e_avail_j);
    float    pset_r = clampf((pwr_lim.p_set - CAN_PSET_U8_OFS_W) * (1.0f / CAN_PSET_U8_LSB_W), 0.0f, 255.0f);
    tx_buf[0] = (uint8_t)((uint16_t)pch_c & 0xFFU);
    tx_buf[1] = (uint8_t)((uint16_t)pch_c >> 8U);
    tx_buf[2] = status;
    tx_buf[3] = (uint8_t)(avail_c & 0xFFU);
    tx_buf[4] = (uint8_t)(avail_c >> 8U);
    tx_buf[5] = (uint8_t)(e_c & 0xFFU);
    tx_buf[6] = (uint8_t)(e_c >> 8U);
    tx_buf[7] = (uint8_t)(pset_r + 0.5f);
#else
    /* v1.0：[0..1] P_Chassis | [2] SOC % | [3] 状态字 | [4..5] P_avail | [6..7] P_set 0.1 W */
    uint16_t pset_c = CanComm_ToU16x10(pwr_lim.p_set);
    tx_buf[0] = (uint8_t)((uint16_t)pch_c & 0xFFU);
    tx_buf[1] = (uint8_t)((uint16_t)pch_c >> 8U);
    tx_buf[2] = CanComm_CalcSocPct();
    tx_buf[3] = status;
    tx_buf[4] = (uint8_t)(avail_c & 0xFFU);
    tx_buf[5] = (uint8_t)(avail_c >> 8U);
    tx_buf[6] = (uint8_t)(pset_c & 0xFFU);
    tx_buf[7] = (uint8_t)(pset_c >> 8U);
#endif

    FDCAN_TxHeaderTypeDef tx_hdr = { 0 };
    tx_hdr.Identifier          = board_cfg->can_tx_id;
    tx_hdr.IdType              = FDCAN_STANDARD_ID;
    tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
    tx_hdr.DataLength          = FDCAN_DLC_BYTES_8;
    tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_hdr.MessageMarker       = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_hdr, tx_buf) == HAL_OK)
    {
        can_comm.tx_cnt++;
    }
    else
    {
        can_comm.tx_err_cnt++;
    }
}

/* ======================================================================
 *                 2. FDCAN2 初始化、接收回调与 1 kHz 巡检
 * ====================================================================== */

/**
 * @brief  初始化 FDCAN2：过滤器、全局拒收、中断优先级 (1,0)，然后启动
 * @note   必须在 BoardCfg_Init() 之后调用
 */
HAL_StatusTypeDef CanComm_Init(void)
{
    can_comm.p_set_cmd     = board_cfg->p_set_fallback;
    can_comm.buf_energy_j  = 0.0f;
    can_comm.ctrl_mode     = CAN_CTRL_NORMAL;
    can_comm.online        = 0U;
    can_comm.clear_flt_req = 0U;
    can_comm.offline_ms    = CAN_TIMEOUT_MS;
    can_comm.buf_valid     = 0U;
    can_comm.rx_bad_cnt    = 0U;
    last_cmd_raw           = (uint8_t)CAN_CTRL_CLEAR_FAULT;
    tx_div_ms              = 0U;
    busoff_div_ms          = 0U;

    /* 与 68 kHz HRTIM / 1 kHz TIM6 同为 (1, 0)，互不抢占 */
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, 1U, 0U);
    HAL_NVIC_SetPriority(FDCAN2_IT1_IRQn, 1U, 0U);

    /* CubeMX 里 StdFiltersNbr 若为 0，这里补成 1 并重新初始化，保证过滤器生效 */
    if (hfdcan2.Init.StdFiltersNbr < 1U)
    {
        (void)HAL_FDCAN_Stop(&hfdcan2);
        hfdcan2.Init.StdFiltersNbr = 1U;
        if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
        {
            return HAL_ERROR;
        }
    }

    /* 双 ID 标准帧过滤：只放行 can_rx_id 和 can_rx_id2（默认都是 0x666）进入 RX FIFO0 */
    FDCAN_FilterTypeDef flt = { 0 };
    flt.IdType       = FDCAN_STANDARD_ID;
    flt.FilterIndex  = 0U;
    flt.FilterType   = FDCAN_FILTER_DUAL;
    flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    flt.FilterID1    = board_cfg->can_rx_id;
    flt.FilterID2    = board_cfg->can_rx_id2;
    if (HAL_FDCAN_ConfigFilter(&hfdcan2, &flt) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 未匹配的标准帧、扩展帧、远程帧全部拒收，底盘电机帧不会进中断 */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,
                                     FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_FDCAN_Start(&hfdcan2);
}

/**
 * @brief  RX FIFO0 回调：取空 FIFO，只解析 DLC = 8 的标准数据帧
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (hfdcan->Instance != FDCAN2) return;
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) return;

    FDCAN_RxHeaderTypeDef rx_hdr;
    uint8_t               rx_data[8];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK)
        {
            break;
        }

        if ((rx_hdr.IdType      == FDCAN_STANDARD_ID) &&
            (rx_hdr.RxFrameType == FDCAN_DATA_FRAME)  &&
            (rx_hdr.DataLength  == FDCAN_DLC_BYTES_8))
        {
            CanComm_UnpackRx(rx_hdr.Identifier, rx_data);
        }
        else
        {
            can_comm.rx_bad_cnt++;   /* 短帧、远程帧：丢弃，也不刷新在线状态 */
        }
    }
}

/**
 * @brief  1 kHz 巡检（TIM6 回调调用）：
 *           1) 断联看门狗：从在线变为断联时回落保底功率，只执行一次
 *           2) Bus-Off 恢复：每 100 ms 检查一次
 *           3) 按 board_cfg->can_tx_period_ms 发送回传帧（故障停机期间也照常上报）
 */
void CanComm_Tick_1ms(void)
{
    /* 1. 断联看门狗 */
    if (can_comm.offline_ms < 0xFFFFU)
    {
        can_comm.offline_ms++;
    }
    if (can_comm.offline_ms >= CAN_TIMEOUT_MS)
    {
        if (can_comm.online)
        {
            can_comm.online    = 0U;
            can_comm.ctrl_mode = CAN_CTRL_NORMAL;
            can_comm.buf_valid = 0U;
            last_cmd_raw       = (uint8_t)CAN_CTRL_CLEAR_FAULT;   /* 重连后第一帧为 3 也不触发清故障 */
            pwr_lim.p_set      = board_cfg->p_set_fallback;       /* 断联期间 Buffer_Loop 不写 p_set */
            pwr_lim.dis_en     = 1U;
        }
    }

    /* 2. Bus-Off 恢复：线束瞬断或热插拔导致 Bus-Off 后，清 INIT 位重新并网 */
    if (++busoff_div_ms >= CAN_BUSOFF_CHECK_MS)
    {
        busoff_div_ms = 0U;
        if ((hfdcan2.Instance->PSR & FDCAN_PSR_BO) != 0U)
        {
            CLEAR_BIT(hfdcan2.Instance->CCCR, FDCAN_CCCR_INIT);
            can_comm.bus_off_cnt++;
        }
    }

    /* 3. 按配置周期发送回传帧 */
    uint16_t period = board_cfg->can_tx_period_ms;
    if (period == 0U) period = 10U;
    if (++tx_div_ms >= period)
    {
        tx_div_ms = 0U;
        CanComm_SendTelemetry();
    }
}

/**
 * @brief  读取并清零清故障请求
 * @retval 1 = 有请求；0 = 无
 */
uint8_t CanComm_ConsumeClearReq(void)
{
    if (can_comm.clear_flt_req)
    {
        can_comm.clear_flt_req = 0U;
        return 1U;
    }
    return 0U;
}
