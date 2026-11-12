#include "app_motor.h"
#include "pid.h"
#include "app_encoder.h"
#include "app_bat.h"
#include "app_pwm.h"

static PID_TypeDef pid_motor_l; // 左侧电机调速系统PI
static PID_TypeDef pid_motor_r; // 右侧电机调速系统PI

//
// @brief: 初始化左右电机调速系统
// @note : 参数沿用参考工程的Kp=0.5、Ki=7、Kd=0。
//         这是一组初始参数，装上实车后仍应结合响应曲线整定。
//
void App_Motor_Init(void)
{
	PID_Init(&pid_motor_l, 0.5f, 7.0f, 0.0f);
	PID_Init(&pid_motor_r, 0.5f, 7.0f, 0.0f);

	/* PI输出按电机端电压理解，2S电池标称上限按8.4V限幅。 */
	PID_LimitConfig(&pid_motor_l, 8.4f, -8.4f);
	PID_LimitConfig(&pid_motor_r, 8.4f, -8.4f);
}

//
// @brief: 电机调速系统的进程函数
// @note : 参考工程使用PERIODIC宏调度；本工程状态机含阻塞延时，
//         因此改由TIM3更新中断每20ms固定调用一次，函数内部逻辑不变。
//
void App_Motor_Proc(void)
{
	float omega_l;
	float omega_r;
	float ua_l;
	float ua_r;
	float vbat;
	float duty_l;
	float duty_r;

	/* #1. 读取左右侧编码器测得的输出轴角速度，单位rad/s。 */
	omega_l = App_Encoder_GetSpeed_L();
	omega_r = App_Encoder_GetSpeed_R();

	/* #2. 计算左右电机PI控制器输出，结果理解为电机端电压。 */
	ua_l = PID_Compute(&pid_motor_l, omega_l);
	ua_r = PID_Compute(&pid_motor_r, omega_r);

	/* #3. 将期望电压换算为PWM占空比并送给电机驱动。 */
	vbat = App_Bat_Get();
	duty_l = ua_l / vbat * 100.0f;
	duty_r = ua_r / vbat * 100.0f;
	App_PWM_Set_L(duty_l);
	App_PWM_Set_R(duty_r);
}

//
// @brief: 设置左侧电机输出轴目标角速度
// @param: Omega - 目标角速度，单位rad/s
//
void App_Motor_SetOmega_L(float Omega)
{
	PID_ChangeSP(&pid_motor_l, Omega);
}

//
// @brief: 设置右侧电机输出轴目标角速度
// @param: Omega - 目标角速度，单位rad/s
//
void App_Motor_SetOmega_R(float Omega)
{
	PID_ChangeSP(&pid_motor_r, Omega);
}

//
// @brief: 开关电机驱动
// @param: on - 1：工作；0：休眠
//
void App_Motor_Cmd(uint8_t on)
{
	App_PWM_Cmd(on);

	/* 开关驱动时清除PI的历史误差，避免再次启动时沿用旧积分。 */
	PID_Reset(&pid_motor_l);
	PID_Reset(&pid_motor_r);
}
