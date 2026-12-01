/**
 * @file    Power_Function.h
 * @brief   四开关 Buck-Boost 峰值电流模式控制（PCMC）底层接口
 *
 * 功率级拓扑（PCB2_2 + PCB3）：
 *
 *   V_IN(24V) ──Q1(TB1)──┬── SWA ── L1(8.2µH) ── R12(1mΩ) ── SWB ──┬──Q2(TD1)── V_CAP(电容组)
 *                       Q3(TB2)                                    Q4(TD2)
 *                        │                                          │
 *                       PGND                                       PGND
 *
 *   - A 桥（输入侧）：Timer B（PA10 = TB1 → Q1 上管，PA11 = TB2 → Q3 下管）
 *   - B 桥（电容侧）：Timer D（PB14 = TD1 → Q2 上管，PB15 = TD2 → Q4 下管）
 *   - 互补输出 + 硬件死区 45 / (170 MHz × 8) ≈ 33 ns
 *   - 电感电流 I_L 经 R12(1mΩ) + 50 V/V 采样放大 → PB13(COMP5_INP)；
 *     COMP5_INM 接 DAC4 锯齿波；COMP5_OUT(PA9) → HRTIM EEV9，逐周期关断"电流上升段"开关
 *
 * 时钟与时序：
 *   - HRTIM 时钟 170 MHz × 32 = 5.44 GHz，周期 20000 → 开关频率 272 kHz（3.676 µs）
 *   - Master 重复计数 4 次触发一次 MUPD 中断 → 软件控制环 68 kHz（14.7 µs）
 *   - DAC4 锯齿波：Timer B 复位装入起点，每 1000 tick（CMP2）下降一步 → 20 步/周期
 *   - 电流正方向：A 侧 → B 侧（向电容充电）为正
 */
#ifndef __POWER_FUNCTION_H__
#define __POWER_FUNCTION_H__

#include "main.h"
#include "Board_Config.h"   /* AdcCh_t */

/*
 * STM32G474 CCMRAM 段属性；对应段由 STM32G474xx_CCMRAM.ld 分配到 0x10000000，
 * 供高频控制代码和数据使用。CCMRAM：零等待执行/访问，容量有限，且通常不可被
 * DMA/外设直接访问，临时缓冲区不应放在这里。
 *
 * CCM_FUNC：
 *   将函数的机器码放入 .ccmram.text，适用于 68 kHz 控制环、PID、采样和中断
 *   回调等对指令延迟敏感的代码。
 *   用法：CCM_FUNC void Foo(void);
 *         CCM_FUNC void Foo(void) { ... }
 *   限制：不要把所有函数都放入 CCMRAM；大容量固件或调用频率低的函数应继续
 *         放在普通 FLASH 中，避免占满 CCMRAM 并影响链接。
 *
 * CCM_DATA：
 *   将已初始化的可读写变量放入 .ccmram.data；例如带初值的全局/静态控制状态、
 *   标定数组和运行参数。带初值的数据会占用 FLASH 的加载镜像，并由启动代码
 *   在上电时拷贝到 CCMRAM。
 *   用法：CCM_DATA float gain = 1.0f;
 *         CCM_DATA volatile uint32_t counter = 0u;
 *   限制：不要用于没有初值的变量；不要用于局部变量（局部变量由栈分配）。
 *
 * CCM_RODATA：
 *   将只读常量放入 .ccmram.rodata，以减少 FLASH 接口上的读取延迟。
 *   用法：CCM_RODATA const float table[4] = { ... };
 *         CCM_RODATA static const uint16_t sin_tab[] = { ... };
 *   限制：声明和定义时都应使用 const；不得尝试写入该数据。
 *
 * CCM_BSS：
 *   将未初始化或初值为零的变量放入 NOLOAD 型 .ccmbss；该段不占 FLASH，
 *   上电复位后由启动代码清零。适合用于采样缓存、PID 状态和控制环工作区。
 *   用法：CCM_BSS float work_buffer[64];
 *         CCM_BSS volatile uint32_t irq_counter;
 *         CCM_BSS uint32_t acc = 0u;  // 即使写成 0，仍归入该段
 *   限制：不要用于外设/DMA 可访问的缓冲区，也不要假设裸机上电前的数据保留；
 *         .ccmbss 中的值在复位后均应按程序要求重新初始化或由启动代码清零。
 */
#define CCM_FUNC    __attribute__((section(".ccmram.text")))
#define CCM_DATA    __attribute__((section(".ccmram.data")))
#define CCM_RODATA  __attribute__((section(".ccmram.rodata")))
#define CCM_BSS     __attribute__((section(".ccmbss")))

/* ---------------- 峰值电流 ↔ DAC4 码值换算 ----------------
 * 零电流实测码值 ≈ 2041；灵敏度 ≈ 72.5 LSB/A */
#define PCMC_DAC_ZERO_CODE       2041.5f
#define PCMC_DAC_LSB_PER_A       72.5f
#define PCMC_DOWN_I              (16.0f * PCMC_DAC_LSB_PER_A)   /* 12.4 定点步进转安培分母：16 × LSB/A（注意是乘号） */
#define PCMC_STEPS               20.0f                          /* 每周期锯齿波步数 = PCMC_PWM_COUNTER(20000) / CMP2(1000) */
/* ---------------- 功率级物理参数（用于 PCMC_Offset 半纹波 + 关断延迟前馈） ---------------- */
#define PCMC_FSW_HZ              272000.0f                      /* 开关频率 272 kHz（5.44 GHz / 20000） */
#define PCMC_TSW_S               3.6765e-6f                      /* 开关周期 ≈ 3.6765 µs */
#define PCMC_L_H                 8.2e-6f                        /* 主电感 8.2 µH */
#define PCMC_TDELAY_S            185e-9f                        /* 环路总关断传播延迟 ≈ 185 ns（实测拟合值） */
#define PCMC_IBIAS_A             0.48f                          /* DAC4 ↔ COMP5 静态零偏 ≈ 0.48 A（调准 ZERO_CODE 后可改 0） */

/* ---------------- HRTIM 比较寄存器（需与 CubeMX 生成的 hrtim.c 保持一致） ----------------
 * 单周期动作时序（两桥同相，CNT: 0 → 20000）：
 *   CNT = 0           ：Timer B 复位，DAC4 锯齿波装入起点 DAC_step_RST
 *   CNT = CMP1 (500)  ：受控开关开通（Buck 为 Q1，BB / Boost 为 Q4）
 *   CNT < CMP4 (2000) ：EEV9 消隐窗，屏蔽开通尖峰 → 最小导通占空比 (2000-500)/20000 = 7.5%
 *   EEV9 触发         ：电感电流到达锯齿波阈值 → 硬件立即关断受控开关
 *   CNT = CMP3        ：最大占空比兜底关断 */

/* HRTIM Timer B / Timer D 周期：20000 tick @ 5.44 GHz = 3.676 µs（272 kHz） */
#define PCMC_PWM_COUNTER         20000U   /* 周期最大计数值 */

#define PCMC_CMP1_HW             500U      /* 开通时刻（与 hrtim.c 一致） */
#define PCMC_CMP4_HW             2000U     /* 消隐窗口结束时刻（与 hrtim.c 一致） */
#define PCMC_CMP3_BUCK           19400U    /* Buck：Q1 最大占空比 (19400-500)/20000 = 94.5% */
#define PCMC_CMP3_BB_TB          16800U    /* 准直通 BB：A 桥 Q1 CMP3 上限 16800（84% 提效设定） */
#define PCMC_BB_DA_MAX           ((float)(PCMC_CMP3_BB_TB - PCMC_CMP1_HW) / (float)PCMC_PWM_COUNTER)  /* = 0.815 */
#define PCMC_BB_DA_MIN           0.70f     /* A 桥自适应占空比下限 */
#define PCMC_BB_DB_TARGET        0.15f     /* BB 下 Q4 目标占空比：远离 7.5% 消隐下限和实测约 11% 的最窄脉冲 */
#define PCMC_CMP3_BB_TD          10000U    /* 准直通 BB：B 桥 Q4 正常最大占空比 47.5% */
#define PCMC_CMP3_BOOST          10000U    /* Boost：B 桥 Q4 正常最大占空比 47.5% */

/* ---------------- 电压上限与三模式迟滞切换压比（r = V_CAP / V_IN） ---------------- */
//#define PCMC_VCAP_MAX            23.7f     /* 默认初值；运行期由 Board_Config 的 cap_pack->v_cap_max 决定 */
     /* 9S 电容组软件目标电压上限 (V)（电容额定 24.3 V） */
#define PCMC_VCAP_OVP_TRIG       24.0f     /* 超过此电压后才启动 BB/Boost 占空比硬限压，平时不干涉 COMP5 */
#define PCMC_VCAP_LIMIT          25.5f     /* 过压介入时占空比钳位对应的理论上限（考虑约 5% 损耗后实测约 24.3 V） */

#define PCMC_BB_ENTER_RATIO      0.89f     /* Buck → 准直通 BB（24 V 输入约 21.4 V 切入，D_B ≈ 15.7%） */
#define PCMC_BB_EXIT_RATIO       0.85f     /* 准直通 BB → Buck（D_B ≈ 11.8%，高于 7.5% 消隐下限） */
#define PCMC_BOOST_ENTER_RATIO   1.20f     /* 准直通 BB → Boost（输入跌至约 19.8 V 以下） */
#define PCMC_BOOST_EXIT_RATIO    1.15f     /* Boost → 准直通 BB */

/* 三种工作模式 */
typedef enum {
    MODE_BUCK       = 0u,   /* 同步降压：Q2 常通，Q1/Q3 受 EEV9 控制 */
    MODE_BUCK_BOOST = 1u,   /* 准直通升降压：Q1 固定 75%，Q4/Q2 受 EEV9 控制 */
    MODE_BOOST      = 2u    /* 同步升压：Q1 常通，Q4/Q2 受 EEV9 控制 */
} PCMC_Mode_t;

/* 采样物理量汇总结构体（便于调试器集中观测，单位 V / A / W） */
struct Parameter
{
    float Vin;        /* 输入母线电压 */
    float Vcap;       /* 电容端电压 */
    float Il;         /* 电感平均电流 */
    float I_cap;      /* 电容侧电流（充电为正） */
    float I_bat;      /* 输入侧电流 */

    float P_In;       /* 输入功率 = Vin × I_bat */
    float P_Cap;      /* 电容功率 = Vcap × I_cap */
    float P_Chassis;  /* 底盘功率 = P_In − P_Cap（含超电变换器损耗，偏保守；CAN 回传取周期平均） */
};

/* 经标定和低通滤波后的五路物理量（下标见 Board_Config.h 的 AdcCh_t） */
extern volatile float measure[ADC_CH_COUNT];
extern volatile PCMC_Mode_t pcmc_mode;
extern volatile struct Parameter Sampling;

extern volatile float pcmc_bb_da;          /* BB 下 A 桥当前占空比 D_A（自适应） */
/* ---------------- 底层接口函数 ---------------- */
HAL_StatusTypeDef ADC_Init(void);
void        ADC_Sample(void);
float       ADC_TakeChassisAvg(void);      /* 取出并清零底盘功率累加值，返回上次调用以来的平均值 (W) */
uint32_t    PCMC_SetPeakCurrent(float il_peak_a, uint32_t step_data);
uint32_t    PCMC_CalcStep(PCMC_Mode_t mode, float vin, float vcap);
float       PCMC_Offset(PCMC_Mode_t mode, float vin, float vcap, uint32_t step);
void        PCMC_ApplyModeRegs(PCMC_Mode_t mode);
float       PCMC_Gain(PCMC_Mode_t mode, float vin, float vcap);
void        PCMC_ClampBoostDuty(float vin, float vcap);
PCMC_Mode_t PCMC_PickMode(float vin, float vcap);
uint8_t     PCMC_UpdateMode(float vin, float vcap);
void        PCMC_UpdateBBDuty(float vin, float vcap);

#endif
