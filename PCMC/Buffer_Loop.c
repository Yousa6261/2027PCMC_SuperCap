/**
 * @file    Buffer_Loop.c
 * @brief   裁判系统缓冲能量外环实现（1 kHz，TIM6 回调调用，与 68 kHz 控制环同为 NVIC (1,0) 不互相抢占）
 *
 * 输入由调用方传入（User_Task.c 从 can_comm 取值），本模块不直接依赖 CAN 结构体，便于单独测试。
 */
#include "Buffer_Loop.h"
#include "Power_Limit.h"   /* pwr_lim */
#include "Can_Comm.h"      /* CAN_P_SET_MIN_W / CAN_P_SET_MAX_W */
#include "User_Task.h"     /* clampf */

volatile BufLoop_t buf_loop = {
    BUF_EN_DEFAULT, BUF_Z_REF_DEFAULT, BUF_KZ_DEFAULT, BUF_P_MARGIN_DEFAULT,
    BUF_DP_UP_DEFAULT, BUF_DP_DN_DEFAULT, BUF_SLEW_UP_DEFAULT,
    0.0f, 0.0f, 0.0f, 0.0f, 0U
};

/**
 * @brief  初始化：输出从当前功率上限（上电时为 45 W 保底值）开始
 * @note   在 CanComm_Init() 之后调用
 */
void BufLoop_Init(void)
{
    buf_loop.p_out    = pwr_lim.p_set;
    buf_loop.p_target = pwr_lim.p_set;
    buf_loop.active   = 0U;
}

/**
 * @brief  1 kHz 外环更新
 * @param  online   CAN 是否在线（can_comm.online）
 * @param  pl       主控转发的上限功率 Pl (W)（can_comm.p_set_cmd）
 * @param  z        主控转发的缓冲能量 Z (J)（can_comm.buf_energy_j）
 * @param  z_valid  Z 是否有效（can_comm.buf_valid）
 */
void BufLoop_Tick_1ms(uint8_t online, float pl, float z, uint8_t z_valid)
{
    /* 1. CAN 断联：不写 p_set，跟踪 Can_Comm 回落的保底值，重连后从这里开始斜坡 */
    if (!online)
    {
        buf_loop.active   = 0U;
        buf_loop.p_out    = pwr_lim.p_set;
        buf_loop.p_target = pwr_lim.p_set;
        return;
    }

    pl = clampf(pl, CAN_P_SET_MIN_W, CAN_P_SET_MAX_W);
    buf_loop.pl = pl;

    /* 2. 基础值：Pl 减去测量口径余量 */
    float target = pl - buf_loop.p_margin;

    /* 3. 缓冲能量修正：Z 有效时叠加 Kz × (Z − Z_ref)，并限制在 Pl 上下各 dp 范围内 */
    if (buf_loop.en && z_valid)
    {
        z = clampf(z, 0.0f, BUF_Z_MAX);
        buf_loop.z = z;
        target += buf_loop.kz * (z - buf_loop.z_ref);
        target  = clampf(target, pl - buf_loop.dp_dn, pl + buf_loop.dp_up);
        buf_loop.active = 1U;
    }
    else
    {
        buf_loop.active = 0U;
    }
    target = clampf(target, CAN_P_SET_MIN_W, CAN_P_SET_MAX_W);
    buf_loop.p_target = target;

    /* 4. 下调立即生效，上调限速（避免 Pl 升级或 Z 回满时输入功率一步跳高） */
    float out = buf_loop.p_out;
    if (target < out)
    {
        out = target;
    }
    else
    {
        float up = out + buf_loop.slew_up;
        out = (target < up) ? target : up;
    }
    buf_loop.p_out = out;
    pwr_lim.p_set  = out;
}
