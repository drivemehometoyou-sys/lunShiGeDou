#ifndef PID_H
#define PID_H

#include "stm32f10x.h"

typedef struct
{
	float Kp;                 // 比例系数
	float Ki;                 // 积分系数
	float Kd;                 // 微分系数；速度环中设为0，即PI控制
	float SP;                 // 设定值（Set Point）

	uint64_t t_k_1;           // t[k-1]，上一次运行PID的时刻，单位us
	float err_k_1;            // err[k-1]，上一次的误差
	float err_int_k_1;        // err_int[k-1]，上一次的积分误差

	float UpperLimit;         // 输出上限
	float LowerLimit;         // 输出下限
} PID_TypeDef;

void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd);
void PID_ChangeSP(PID_TypeDef *PID, float SP);
float PID_Compute(PID_TypeDef *PID, float FB);
void PID_LimitConfig(PID_TypeDef *PID, float UpperLimit, float LowerLimit);
void PID_Reset(PID_TypeDef *PID);

#endif
