/**
 * @file    main.c
 * @brief   轮式格斗机器人主入口
 * @details 上电后初始化所有硬件，等待上台信号(手挡左右光电)，然后进入战斗主循环
 */

#include "UP_System.h"
#include "control.h"
#include "app_pwm.h"
#include "app_encoder.h"
#include "app_bat.h"
#include "app_motor.h"

/**
 * @brief  主函数 — 程序入口
 * @note   执行流程:
 *         1. UP_System_Init() 初始化所有硬件 (ADC+DMA, 串口, 定时器等)
 *         2. 等待上台信号: 开启传感器扫描，关闭敌人检测，
 *            检测右启动光电开关(AD15)和左启动光电开关(AD16)均<1000且非0
 *            → 两路与AD11~AD14同型号，手挡检测到物体时输出低电平
 *         3. main_control() 进入无限战斗循环
 */
int main(void)
{
	/* 初始化系统 */
	UP_System_Init();
	App_PWM_Init();
	App_Encoder_Init();
	App_Bat_Init();
	App_Motor_Init();
	App_Motor_Cmd(1);

	/* 等待上台信号 */
	while (1)
	{
		stage_scan_flag = 1;		/* 开启传感器扫描，让中断更新AD15/AD16 */
		enemy_scan_flag = 0;		/* 关闭敌人检测，还没上台不需要找敌人 */

		/* AD15/AD16与防掉台开关同型号；手挡检测到物体时输出低电平。
		   两路均<1000且非0时触发上台。 */
		if (AD15 < START_TRIGGER_THRESHOLD && AD16 < START_TRIGGER_THRESHOLD &&
			AD15 != 0 && AD16 != 0)
		{
			break;
		}
		UP_delay_ms(10);
	}

	/* 进入战斗主循环 */
	main_control();
}
