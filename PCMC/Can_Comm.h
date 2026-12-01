/**
 * @file    Can_Comm.h
 * @brief   超电 FDCAN2 通信：协议收发、断联保护、Bus-Off 自恢复
 *          完整协议说明与主控侧示例见 Doc/超电CAN通信协议手册.md（协议版本 v1.1，2026-11-30）
 *
 * 中断与实时性：
 *   - FDCAN2_IT0 / IT1 优先级 (1, 0)，与 68 kHz HRTIM Master、1 kHz TIM6 同级，互不抢占，共享变量无需加锁
 *   - 硬件过滤器只放行 board_cfg->can_rx_id / can_rx_id2（默认都是 0x666），其余帧全部拒收，
 *     底盘总线上的电机帧不会进中断
 *
 * 总线：经典 CAN，1 Mbps，标准帧，小端序，DLC 固定 8 字节（非 8 字节帧丢弃并计入 rx_bad_cnt）
 *
 * [主控 → 超电]  ID = 0x666（board_cfg->can_rx_id），建议 1 kHz（裁判数据本身 10 Hz）
 *   Byte[0..1] uint16  上限功率 Pl × 100 (0.01 W/LSB)，超电限幅到 20~150 W
 *   Byte[2]    uint8   控制命令：0 正常；1 待机停波；2 只充电不放电；3 清除锁死故障（边沿触发，见下）
 *                      其他值按 0 处理
 *   Byte[3..4] uint16  裁判缓冲能量 Z × 100 (0.01 J/LSB)；0xFFFF = 无效（裁判离线或主控未收到数据）
 *   Byte[5..7]         预留，填 0
 *
 * [超电 → 主控]  ID = 0x233（board_cfg->can_tx_id），周期 = board_cfg->can_tx_period_ms（当前 1 ms）
 *   v1.1（CAN_PROTO_V11 = 1，默认）：
 *   Byte[0..1] int16   底盘功率 P_Chassis × 10 (0.1 W/LSB)，发送周期内平均，
 *                      = (P_In − P_Cap) − 变换器损耗估计（贴近电机真实功率），刹车回馈时为负
 *   Byte[2]    uint8   状态字：bit0~3 故障码 pwm_fault；bit4 正在发波；bit5 CAN 在线；
 *                              bit6 板卡 UID 已注册；bit7 电容组（1 = 9S60F，0 = 7S3P25F）
 *   Byte[3..4] uint16  母线侧可用放电功率 P_avail × 10 (0.1 W/LSB)：满流 ESR 压降、放电损耗已扣除；
 *                      不发波或禁止放电时为 0
 *   Byte[5..6] uint16  母线侧可用能量 E × 10 (0.1 J/LSB) = ½·C_est·(V_OCV² − V_cut²) × η_dis
 *   Byte[7]    uint8   生效的输入功率上限 P_set = 20 W + raw × 0.5 W（20 ~ 147.5 W）
 *   v1.0（CAN_PROTO_V11 = 0）：[0..1] P_Chassis | [2] SOC % | [3] 状态字 | [4..5] P_avail | [6..7] P_set 0.1 W
 *
 * 清故障边沿规则：只有 Byte[2] 从“非 3”变成 3 的那一帧生效。上电和每次断联重连后，
 *   边沿状态视为“上一帧是 3”，所以第一帧就是 3 不会触发，主控必须先发一帧其他值再发 3。
 *
 * 断联保护：连续 CAN_TIMEOUT_MS 收不到合法的 0x666 帧 → 判定断联：
 *   功率上限回落 board_cfg->p_set_fallback（45 W）、允许放电、Z 标记无效、控制命令恢复正常
 */
#ifndef __CAN_COMM_H__
#define __CAN_COMM_H__

#include "main.h"

/* ---------------- 协议版本选择 ---------------- */
#ifndef CAN_PROTO_V11
#define CAN_PROTO_V11           1        /* 1 = v1.1 回传帧格式（默认）；0 = 切回 v1.0 格式 */
#endif
#define CAN_PSET_U8_OFS_W       20.0f    /* v1.1 Byte[7] P_set 偏移 (W) */
#define CAN_PSET_U8_LSB_W       0.5f     /* v1.1 Byte[7] P_set 分辨率 (W/LSB) */

/* ---------------- 断联保护、限幅与协议常量 ---------------- */
#define CAN_TIMEOUT_MS          500U     /* 超过 500 ms 未收到合法主控帧 → 判定 CAN 断联 */
#define CAN_BUSOFF_CHECK_MS     100U     /* 每 100 ms 检查一次 Bus-Off 并尝试恢复 */
#define CAN_P_SET_MIN_W         20.0f    /* 接受的上限功率最小值 (W)，防异常帧下发 0 */
#define CAN_P_SET_MAX_W         150.0f   /* 接受的上限功率最大值 (W)，满级 120 W + 外环 15 W 仍在范围内 */
#define CAN_Z_INVALID           0xFFFFU  /* Byte[3..4] 等于该值表示缓冲能量无效 */
/* 可补功率 P_avail 与可用能量 E 的计算已移到 Pwr_Est 模块（母线侧口径） */

/* ---------------- 主控下发控制命令（Byte[2]） ---------------- */
typedef enum {
    CAN_CTRL_NORMAL      = 0U,   /* 正常双向充放电 */
    CAN_CTRL_STANDBY     = 1U,   /* 待机停波（无故障平滑停机） */
    CAN_CTRL_CHARGE_ONLY = 2U,   /* 只充电，禁止放电补能 */
    CAN_CTRL_CLEAR_FAULT = 3U    /* 清除锁死故障（边沿触发） */
} CanCtrlMode_t;

/* ---------------- 回传帧状态字（v1.1 Byte[2]）位定义 ---------------- */
typedef enum {
    CAN_ST_FAULT_MASK = 0x0FU,       /* bit0~3：故障码 SysFault_t（0~15） */
    CAN_ST_RUNNING    = (1U << 4U),  /* bit4：1 = 正在闭环发波 */
    CAN_ST_ONLINE     = (1U << 5U),  /* bit5：1 = 超电认为 CAN 在线 */
    CAN_ST_UID_OK     = (1U << 6U),  /* bit6：1 = 板卡 UID 已注册 */
    CAN_ST_PACK_9S    = (1U << 7U)   /* bit7：1 = 9S60F，0 = 7S3P25F */
} CanStatusBit_t;

/* ---------------- CAN 实时状态（调试器可直接 Watch） ---------------- */
typedef struct {
    float         p_set_cmd;      /* 主控最新下发的上限功率 Pl (W)，已限幅 */
    float         buf_energy_j;   /* 主控最新下发的缓冲能量 Z (J)，仅 buf_valid = 1 时有意义 */
    CanCtrlMode_t ctrl_mode;      /* 当前生效的控制命令 */
    uint8_t       online;         /* 1 = CAN 在线；0 = 断联（已回落 45 W 保底） */
    uint8_t       clear_flt_req;  /* 1 = 收到清故障边沿（由状态机消费后清零） */
    uint16_t      offline_ms;     /* 距上次收到合法主控帧的毫秒数 */
    uint32_t      rx_cnt;         /* 累计收到的合法主控帧 */
    uint32_t      tx_cnt;         /* 累计成功放入发送队列的回传帧 */
    uint32_t      tx_err_cnt;     /* 发送队列满或失败次数 */
    uint32_t      bus_off_cnt;    /* 检测到 Bus-Off 并尝试恢复的次数 */
    uint8_t       last_rx[8];     /* 最近一次合法主控帧的原始 8 字节（核对协议用） */
    uint8_t       buf_valid;      /* 1 = 缓冲能量 Z 有效；0 = 主控发了 0xFFFF 或 CAN 断联 */
    uint32_t      rx_bad_cnt;     /* 丢弃的非 8 字节或非数据帧计数 */
} CanComm_t;

extern volatile CanComm_t can_comm;

/* ---------------- 对外接口 ---------------- */
HAL_StatusTypeDef CanComm_Init(void);              /* 配置过滤器、全局拒收、NVIC (1,0) 并启动 FDCAN2 */
void              CanComm_Tick_1ms(void);          /* TIM6 1 kHz：断联看门狗 + Bus-Off 恢复 + 按周期发送回传帧 */
uint8_t           CanComm_ConsumeClearReq(void);   /* 读取并清零清故障请求 */

#endif
