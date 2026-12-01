/**
 * @file    Board_Config.h
 * @brief   第 5 步：基于 STM32G474 96 位芯片 UID 的多板卡 / 多机器人自动配置模块
 *
 * 设计目的：
 *   - 同一份固件可通烧所有超电板，无需为不同板卡 / 不同车反复改宏重编；
 *   - 上电时自动读取 96 位 UID（HAL_GetUIDw0/w1/w2），在 board_table[] 中查表加载：
 *       1) 该板实测 5 路 ADC 标定系数 cal[5]（V_IN / I_BAT / I_L / I_CAP / V_CAP）
 *       2) 该板 DAC4 / COMP5 零点微调参数
 *       3) 该车配套电容组规格（9 串 60 F 或 7 串 3 并 25 F，联动软件上限 + ADC2 AWD1 硬件过压阈值 + ESR）
 *       4) 该车 CAN 接收/回传标准帧 ID、回传周期（如 1 ms / 10 ms / 20 ms）与断联保守功率
 *   - 未录入配置表的新板：强制使用更低耐压的 7S 安全参数并置 board_uid_matched = 0（禁止自动启波，
 *     但 ADC 采样与 raw_long[5] 照常运行，方便直接连调试器读 mcu_uid[0..2] 并完成标定）。
 *
 * 新增板卡步骤（仅需 2 步）：
 *   1. 烧录固件上电，在调试器 Watch 中读取 mcu_uid[0]、mcu_uid[1]、mcu_uid[2]；
 *   2. 在 Board_Config.c 的 board_table[] 中复制一段模板，填入该板 UID、cal[5]、电容组型号与 CAN 参数。
 */
#ifndef __BOARD_CONFIG_H__
#define __BOARD_CONFIG_H__

#include "main.h"

/* ---------------- 线性标定系数：物理量 = k × ADC原始码 + b ---------------- */
typedef struct {
    float k;
    float b;
} BoardCal_t;

/* ---------------- 5 路 ADC 采样 / 标定通道下标 ---------------- */
typedef enum {
    ADC_CH_VIN   = 0U,   /* 输入母线电压 V_IN */
    ADC_CH_IBAT  = 1U,   /* 输入总电流   I_BAT */
    ADC_CH_IL    = 2U,   /* 电感平均电流 I_L */
    ADC_CH_ICAP  = 3U,   /* 电容侧电流   I_CAP（充电为正） */
    ADC_CH_VCAP  = 4U,   /* 电容端电压   V_CAP */
    ADC_CH_COUNT = 5U
} AdcCh_t;

/* ---------------- 电容组型号枚举 ---------------- */
typedef enum {
    CAP_PACK_7S3P25F = 0U,   /* 7 串 3 并 2.7 V 25 F（等效 10.71 F，额定 18.9 V，全程 Buck） */
    CAP_PACK_9S60F   = 1U,   /* 9 串 1 并 2.7 V 60 F（等效 6.67 F，额定 24.3 V，Buck + BB）  */
    CAP_PACK_COUNT   = 2U
} CapPackId_t;

/* ---------------- 变换器损耗模型（底盘功率补偿 / 可用功率估算用） ----------------
 * P_loss = p_board_w + (发波时) a0 + a1·|I_L| + a2·I_L²   (W)
 * 按 I_L 符号分充电 / 放电两组，按工作模式分 Buck / BB 两组（Boost 极少出现，复用 BB 系数）。
 * 系数由台架标定拟合得到（Doc/超电功率标定流程.md），会把本板电流/电压传感器误差一起吸收，所以每块板单独填。 */
typedef enum {
    LOSS_CHG       = 0U,   /* I_L > 0：向电容充电 */
    LOSS_DIS       = 1U,   /* I_L < 0：电容向母线放电 */
    LOSS_DIR_COUNT = 2U
} LossDir_t;

typedef enum {
    LOSS_BUCK       = 0U,  /* Buck 模式 */
    LOSS_BB         = 1U,  /* Buck-Boost / Boost 模式 */
    LOSS_MODE_COUNT = 2U
} LossMode_t;

typedef struct {
    float a0;              /* 常数项 (W)：开关损耗、驱动损耗等 */
    float a1;              /* 一次项 (W/A) */
    float a2;              /* 二次项 (W/A²)：导通损耗 */
} LossCoef_t;

typedef struct {
    float      p_board_w;  /* 本板静态自耗 + 采样零偏 (W)：停波、空载时 P_In − P_Cap 的实测值 */
    LossCoef_t c[LOSS_DIR_COUNT][LOSS_MODE_COUNT];
    uint8_t    valid;      /* 0 = 未标定：不做补偿，效率按 0.95 估算（与 v1.0 行为一致） */
} LossModel_t;

/* ---------------- 电容组电气与保护参数集 ---------------- */
typedef struct {
    const char *name;        /* 型号说明（仅供调试查看） */
    float       c_nom_f;     /* 等效容量标称值 (F)：可用能量估算的初值，在线辨识的限幅中心 */
    float       v_target;    /* 默认满充目标电压 (V)（每节留 ~0.1 V 均衡裕量） */
    float       v_cap_max;   /* 软件目标电压硬上限 (V) */
    float       v_ovp_trig;  /* BB / Boost 条件占空比限压启动电压 (V) */
    float       v_ovp_limit; /* BB / Boost 条件占空比限压理论上限 (V) */
    float       v_hw_ovp;    /* ADC2 AWD1 (FLT4) 硬件过压保护电压 (V)（初始化时按本板 cal[4] 换算成码值） */
    float       esr_ohm;     /* 电容组 + 线束等效内阻 (Ω)，用于开路电压 V_OCV 估算与断连判据 */
    float       v_start_min; /* 同步启波最低电容电压 (V)（由 24 V 输入与 Buck 7.5% 消隐决定，固定 3.0 V） */
    float       v_cutoff;    /* 低电量停止放电电压 (V)（5.0 V 处放电限流连续归零） */
    float       v_low;       /* 低电量线性降额上限电压 (V)（5~8 V 线性放开） */
    float       i_cap_max;   /* 电容侧额定最大充/放电电流 (A) */
    float       i_l_max;     /* 电感侧平均电流指令硬上限 I_max (A) */
} CapPack_t;

/* ---------------- 单块超电板完整配置（按 96 位 UID 唯一绑定） ---------------- */
typedef struct {
    uint32_t     uid[3];            /* STM32G474 96 位芯片唯一 ID：{UIDw0, UIDw1, UIDw2} */
    const char  *name;              /* 板卡 / 机器人备注名 */
    BoardCal_t   cal[ADC_CH_COUNT]; /* 按 AdcCh_t 下标：[VIN / IBAT / IL / ICAP / VCAP] */
    float        dac_zero_code;     /* DAC4 零电流码值（默认 2041.5f） */
    float        i_bias_a;          /* DAC4 ↔ COMP5 静态零偏 (A)（默认 0.48f） */
    CapPackId_t  pack_id;           /* 配套电容组型号（CAP_PACK_9S60F 或 CAP_PACK_7S3P25F） */
    uint16_t     can_rx_id;         /* 接收主控控制帧的标准帧 ID（如 0x666） */
    uint16_t     can_rx_id2;        /* 双 ID 过滤器的第 2 个接收 ID；不用时填与 can_rx_id 相同的值。
                                     * 注意不要用 0x1FF / 0x200 / 0x1FE / 0x2FE 等大疆电机控制帧 ID */
    uint16_t     can_tx_id;         /* 回传超电遥测帧的标准帧 ID（如 0x233） */
    uint16_t     can_tx_period_ms;  /* CAN 回传周期 (ms)：1=1kHz、5=200Hz、10=100Hz、20=50Hz */
    float        p_set_fallback;    /* CAN 断联时的保守功率上限 (W)（默认 45.0f） */
    float        i_in_max;          /* 输入侧最大电流限制 (A)（上车接 6S 电池建议 10~12 A，台架可设 4 A） */
    LossModel_t  loss;              /* 本板变换器损耗标定系数（未标定时 valid = 0） */
} BoardProfile_t;

/* ---------------- 调试观测与全局只读配置指针 ---------------- */
extern volatile uint32_t     mcu_uid[3];          /* 当前芯片 96 位 UID（调试器直接读取录入配置表） */
extern volatile uint8_t      board_uid_matched;   /* 1 = 已匹配到注册表项；0 = 未注册新板（安全禁启） */
extern volatile uint8_t      board_index;         /* 匹配到的 board_table 下标；0xFF = 使用安全默认配置 */
extern const BoardProfile_t *board_cfg;           /* 当前生效的单板配置（永不为 NULL） */
extern const CapPack_t      *cap_pack;            /* 当前生效的电容组配置（永不为 NULL） */

/* ---------------- 对外接口 ---------------- */
void     BoardCfg_Init(void);                     /* 读取 UID 并匹配配置（必须在 ADC_Init / CanComm_Init 之前调用） */
uint32_t BoardCfg_CalcVcapAwdCode(void);          /* 按当前板 cal[4] 将 cap_pack->v_hw_ovp 换算为 ADC2 AWD1 原始码 */

#endif
