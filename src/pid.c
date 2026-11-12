#include "pid.h"
#include "delay.h"

//
// @brief: PID初始化
// @param: PID - PID结构体指针
// @param: Kp  - 比例系数
// @param: Ki  - 积分系数
// @param: Kd  - 微分系数
//
void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd)
{
	PID->Kp = Kp;
	PID->Ki = Ki;
	PID->Kd = Kd;
	PID->SP = 0.0f;
	PID->t_k_1 = 0;
	PID->err_k_1 = 0.0f;
	PID->err_int_k_1 = 0.0f;
	PID->UpperLimit = 3.4e+38f;
	PID->LowerLimit = -3.4e+38f;
}

//
// @brief: 设置PID输出限幅
//
void PID_LimitConfig(PID_TypeDef *PID, float UpperLimit, float LowerLimit)
{
	PID->UpperLimit = UpperLimit;
	PID->LowerLimit = LowerLimit;
}

//
// @brief: 改变设定值SP
//
void PID_ChangeSP(PID_TypeDef *PID, float SP)
{
	PID->SP = SP;
}

//
// @brief: 执行一次PID计算
// @param: FB - 编码器测得的反馈值
// @note : Kd设为0时，下面的通用PID算法实际就是PI算法
//
float PID_Compute(PID_TypeDef *PID, float FB)
{
	float err = PID->SP - FB;
	uint64_t t_k = GetUs();
	float deltaT = (t_k - PID->t_k_1) * 1.0e-6f;
	float err_dev = 0.0f;
	float err_int = 0.0f;
	float COp;
	float COi;
	float COd;
	float CO;

	if (PID->t_k_1 != 0)
	{
		err_dev = (err - PID->err_k_1) / deltaT;
		/* 梯形积分：用本次误差和上次误差的平均值乘以时间。 */
		err_int = PID->err_int_k_1 +
			(err + PID->err_k_1) * deltaT * 0.5f;
	}

	COp = PID->Kp * err;
	COi = PID->Ki * err_int;
	COd = PID->Kd * err_dev;
	CO = COp + COi + COd;

	/* 保存本次数据，供下一次计算使用。 */
	PID->t_k_1 = t_k;
	PID->err_k_1 = err;
	PID->err_int_k_1 = err_int;

	/* 输出限幅：PI输出在本工程中表示期望电机端电压。 */
	if (CO > PID->UpperLimit)
		CO = PID->UpperLimit;
	else if (CO < PID->LowerLimit)
		CO = PID->LowerLimit;

	/* 保留参考工程的简单积分限幅方式，避免积分无限增大。 */
	if (PID->err_int_k_1 > PID->UpperLimit)
		PID->err_int_k_1 = PID->UpperLimit;
	else if (PID->err_int_k_1 < PID->LowerLimit)
		PID->err_int_k_1 = PID->LowerLimit;

	return CO;
}

//
// @brief: 对PID控制器进行复位
//
void PID_Reset(PID_TypeDef *PID)
{
	PID->t_k_1 = 0;
	PID->err_k_1 = 0.0f;
	PID->err_int_k_1 = 0.0f;
}
