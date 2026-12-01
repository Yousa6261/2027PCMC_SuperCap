/**
 * @file    PID.c
 * @brief   增量式（速度型）PID 实现，算法说明见 PID.h
 */
#include "stm32g4xx.h"                  // Device header
#include "main.h"

#include "PID.h"
#include "arm_math.h"
#include "Power_Function.h"             /* 提供 CCM_FUNC 宏 */
#include "User_Task.h"

/* 在线修改 PID 参数：只改系数，OUT 和历史误差保持不变，所以不会产生输出跳变 */
inline void PID_Reinit(PID *loop, float kp, float ki, float kd)
{
	if (loop == NULL)
	{
		return;
	}
	loop->KP = kp;
	loop->KI = ki;
	loop->KD = kd;
}

/* 初始化：设置系数并把所有状态清零。
 * 注意：PowerControl_Init() 只在上电时调用一次，之后在调试器里改 P_pid[] 数组不会生效，
 *       在线调参请直接改 P_loop.KP / P_loop.KI。 */
inline void PID_Init(PID *loop, float kp, float ki, float kd)
{
	if (loop == NULL)
	{
		return;
	}
	loop->KP = kp;
	loop->KI = ki;
	loop->KD = kd;

	loop->P_OUT = 0.0f;
	loop->I_OUT = 0.0f;
	loop->D_OUT = 0.0f;
	loop->OUT = 0.0f;
	// loop->target_OUT = 0.0f;
	// // loop->target[0] = 0.0f;
	// // loop->target[1] = 0.0f;
	loop->err[0] = 0.0f;
	loop->err[1] = 0.0f;
	loop->err[2] = 0.0f;
}
	
/**
 * @brief  增量式 PID 单拍计算（放在 CCMRAM 中运行，68 kHz 调用）
 * @param  err      本拍误差 = 目标值 - 反馈值
 * @param  out_max  输出上限（同时起到抗积分饱和作用）
 * @param  out_min  输出下限
 *
 *   ΔOUT = KP·(e - e1) + KI·e + KD·(e - 2·e1 + e2)
 *   OUT  = clamp(OUT + ΔOUT, out_min, out_max)
 *
 * 因为 OUT 被钳位后下一拍从钳位值继续累加，积分不会"卷"到限幅之外，
 * 所以不需要单独的抗饱和逻辑。
 */
CCM_FUNC void PID_CAL(PID *loop, float err, float out_max, float out_min)
{
	if (loop == NULL || out_max < out_min)
	{
		return;
	}

	const float err_1 = loop->err[1];   /* 上一拍误差 e(k-1) */
	const float err_2 = loop->err[2];   /* 上上拍误差 e(k-2) */

	loop->P_OUT = loop->KP * (err - err_1);                      /* 比例增量 */
	loop->I_OUT = loop->KI * err;                                /* 积分增量 */
	loop->D_OUT = loop->KD * (err - (2.0f * err_1) + err_2);     /* 微分增量 */

	/* 累加增量并钳位 */
	loop->OUT += loop->P_OUT + loop->I_OUT + loop->D_OUT;
	if (loop->OUT > out_max)
	{
		loop->OUT = out_max;
	}
	else if (loop->OUT < out_min)
	{
		loop->OUT = out_min;
	}

	/* 误差历史右移 */
	loop->err[2] = err_1;
	loop->err[1] = err;
	loop->err[0] = err;
}

/* 清零输出与历史误差（保留系数）。故障锁存时调用，保证复位后从 0 开始 */
inline void PID_Reset(PID *loop)
{
	if (loop == NULL)
	{
		return;
	}
	loop->P_OUT = 0.0f;
	loop->I_OUT = 0.0f;
	loop->D_OUT = 0.0f;
	// loop->target_OUT = 0.0f;
	// loop->target[0] = 0.0f;
	// loop->target[1] = 0.0f;
	loop->err[0] = 0.0f;
	loop->err[1] = 0.0f;
	loop->err[2] = 0.0f;
	loop->OUT = 0.0f;
}
