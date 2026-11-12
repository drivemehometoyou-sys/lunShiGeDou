#include "app_bat.h"

/*
 * 当前只实现编码器速度闭环，尚未接入电池电压采样电路。
 * 因此先按用户给出的2S电池标称电压8.4V参与占空比换算。
 * 将来增加分压采样或电压检测模块后，只需在本文件更新vbat，
 * app_motor.c中的闭环控制结构无需改动。
 */
static volatile float vbat = 8.4f;

void App_Bat_Init(void)
{
	vbat = 8.4f;
}

void App_Bat_Proc(void)
{
	/* 预留给以后周期更新实测电池电压。 */
}

//
// @brief: 获取电池电压，单位V
//
float App_Bat_Get(void)
{
	return vbat;
}
