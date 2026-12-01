/**
 * @file    PID.h
 * @brief   增量式（速度型）PID 控制器
 *
 * 与常见"位置式 PID"的区别：
 *   位置式：OUT = KP·e + KI·Σe + KD·(e - e1)          —— 需要单独保存积分和
 *   增量式：OUT += KP·(e - e1) + KI·e + KD·(e - 2e1 + e2) —— OUT 本身就是唯一的状态量
 *
 * 换算关系（控制周期 Ts = 1/68 kHz ≈ 14.7 µs）：
 *   - KP：累加后与位置式的比例系数完全等价，单位就是 "输出单位 / 误差单位"（电压环里是 A/V）
 *   - KI：每拍累加一次，等效连续积分增益 Ki_cont = KI × 68000（单位 A/(V·s)）
 *   - KD：等效连续微分增益 Kd_cont = KD / 68000
 *
 * 增量式的好处：
 *   1. 输出钳位（out_max / out_min）天然就是抗积分饱和，不需要额外处理；
 *   2. 切换工作模式时，直接给 OUT 赋一个物理上正确的新值，就是无扰切换。
 *
 * 注意：P_OUT / I_OUT / D_OUT 存的是"本拍的增量"，不是位置式里的 P/I/D 分量，
 *       所以在 EmberProbe 里看到它们只有 1e-5 量级是正常的。
 */
#ifndef _PID_H_
#define _PID_H_

typedef struct
{
	float KP;       /* 比例系数（作用于误差的变化量 e - e1） */
	float KI;       /* 积分系数（作用于本拍误差 e） */
	float KD;       /* 微分系数（作用于误差的二阶差分 e - 2e1 + e2） */

	float err[3];   /* err[0]=本拍误差（与 err[1] 相同，仅供观测），err[1]=上一拍误差，err[2]=上上拍误差 */
	float P_OUT;    /* 本拍比例增量 KP·(e - e1) */
	float I_OUT;    /* 本拍积分增量 KI·e */
	float D_OUT;    /* 本拍微分增量 KD·(e - 2e1 + e2) */
	
	float OUT;      /* 累加后的控制输出（唯一的状态量），已按 out_max / out_min 钳位 */
} PID;

/* 只更新 KP/KI/KD，不清除 OUT 和历史误差（用于在线改参数） */
void PID_Reinit(PID *loop, float kp, float ki, float kd);
/* 设置 KP/KI/KD，并把 OUT、增量和历史误差全部清零（上电初始化用） */
void PID_Init(PID *loop, float kp, float ki, float kd);
/* 计算一拍：err = 目标 - 反馈；结果累加到 loop->OUT 并钳位到 [out_min, out_max] */
void PID_CAL(PID *loop, float err, float out_max, float out_min);
/* 清零 OUT、增量和历史误差，保留 KP/KI/KD（故障停机时用） */
void PID_Reset(PID *loop);

#endif
