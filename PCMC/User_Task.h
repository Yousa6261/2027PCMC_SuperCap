/**
 * @file    User_Task.h
 * @brief   功率控制任务层接口：系统状态机、初始化、共享观测量与内联数学工具
 */
#ifndef __USER_TASK_H__
#define __USER_TASK_H__

#include "main.h"

/* ---------------- 输入母线欠压 / 过压保护与恢复参数（1 kHz TIM6 判定） ---------------- */
#define VIN_UVLO_TH              15.5f     /* 输入欠压关波阈值 (V) */
#define VIN_UVLO_MS              10U       /* 连续低于阈值 10 ms 触发停波 */
#define VIN_OVP_TH               28.5f     /* 输入过压关波阈值 (V)（为动能回收留余量） */
#define VIN_OVP_MS               3U        /* 连续高于阈值 3 ms 触发停波 */

#define VIN_START_MIN            18.5f     /* 上电自检母线最低电压 (V) */
#define VIN_START_MAX            27.5f     /* 上电自检母线最高电压 (V) */
#define VIN_RECOVER_MIN          19.0f     /* 欠/过压自动恢复窗口下限 (V)（带迟滞） */
#define VIN_RECOVER_MAX          26.5f     /* 欠/过压自动恢复窗口上限 (V)（带迟滞） */

/* ---------------- 上电自检与故障恢复时序参数 (ms) ---------------- */
#define SYS_INIT_WAIT_MS         150U      /* 上电等待模拟前端与低通滤波收敛 */
#define SYS_CHECK_HOLD_MS        200U      /* 自检各项连续满足 200 ms 后才允许起波 */
#define SYS_ZERO_I_MAX_A         0.8f      /* 未发波静态电流零点自检上限 (|I_L|, |I_CAP| < 0.8 A) */
#define SYS_ZERO_ERR_MS          500U      /* 零点异常持续 500 ms 判定传感器故障 (pwm_fault = 7) */
#define SYS_PRE_START_MS         2U        /* 写预装载寄存器后等待 2 ms 再开四管 PWM */
#define SYS_RECOVER_HOLD_MS      400U      /* 欠/过压恢复稳定持续时间 */
#define SYS_HW_FLT_COOL_MS       1000U     /* 硬件 FLT 重试冷却时间 */
#define SYS_HW_FLT_MAX_RETRY     2U        /* 硬件 FLT 最多自动重试 2 次，第 3 次永久锁死 */
#define SYS_HW_FLT_CLEAN_MS      10000U    /* 连续正常运行 10 s 后清零硬件 FLT 重试计数 */

/* ---------------- 系统运行状态枚举 ---------------- */
typedef enum {
    SYS_INIT       = 0U,   /* 上电采样收敛 */
    SYS_SELF_CHECK = 1U,   /* 上电自检（UID / V_IN / 零电流 / V_CAP） */
    SYS_PRE_START  = 2U,   /* 非阻塞预装载 → 开启四管 PWM */
    SYS_RUN        = 3U,   /* 68 kHz 正常双向闭环运行 */
    SYS_FAULT_WAIT = 4U,   /* 可恢复故障等待（故障 3/4/5 及限次内的故障 1） */
    SYS_FAULT_LOCK = 5U    /* 致命故障锁死（故障 2=短路、6=电容断连、7=自检/未注册UID、1=硬故障超次） */
} SysState_t;

/* ---------------- 对外共享状态与调试观测量 ---------------- */
extern volatile SysState_t sys_state;      /* 当前系统状态机状态 */
extern volatile uint8_t    pwm_fault;      /* 故障码：0=正常 1=硬件FLT 2=电容短路 3=电容低压 4=输入欠压 5=输入过压 6=电容断连 7=未注册UID/自检失败 */
extern volatile uint8_t    pwm_enabled;    /* 发波使能标志 */
extern volatile uint8_t    auto_start_en;  /* 1 = 上车自动自检启波（默认）；0 = 退回手动置 Dac_start = 1 启波 */
extern volatile uint8_t    uid_bypass_en;  /* 0 = 未注册 UID 禁止启波（默认安全）；1 = 台架调试临时放行 */
extern volatile uint8_t    cal_force_standby; /* 标定用：1 = 无故障平滑停波（等同 CAN 待机命令）；0 = 正常 */
extern volatile uint32_t   fault_src;      /* HRTIM 硬件故障源位掩码 bit0..4 = FLT1..FLT5 */
extern uint32_t            dac_step_auto;
extern uint32_t            DAC_step_RST;
extern volatile float      I_max;          /* 电感平均电流指令上限 (A)：CAN 回传“可补功率”时用于折算 */

/* 浮点限幅 */
__STATIC_FORCEINLINE float clampf(float x, float lo, float hi)
{
    x = (x > lo) ? x : lo;
    return (x < hi) ? x : hi;
}

/* 整数限幅 */
__STATIC_FORCEINLINE int32_t clampi(int32_t x, int32_t lo, int32_t hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* 对称斜坡函数 */
__STATIC_FORCEINLINE float Ramp_float(float target, float cur, float step)
{
    float diff = target - cur;
    if (diff >  step) return cur + step;
    if (diff < -step) return cur - step;
    return target;
}

HAL_StatusTypeDef PowerControl_Init(void);

#endif