/******************************************************************/
//	Copyright (C), 2011-2013, 北京博创 
//  Author   	  	: 陈中元  
//  Reviser				: 乔潇楠
//  Update Date   : 2012/08/01
//  Version   	  : 1.3          
//  Description   : Transplant to v3.5 function library
/******************************************************************/ 

#include "STM32Lib\\stm32f10x.h"
#include "UP_Timer.h"
#include "UP_Globle.h"
#include "UP_System.h"
#include "control.h"
#include "app_motor.h"

u32 g_UP_iTimerCount = 0;				// 定时器累计计数(单位:us)
u32 g_UP_iTimerTime[4] = {0};			// 各通道定时周期(单位:us)
u16 g_UP_TimerCCRVal_L16[4] = {0};		// 各通道定时比较值低16位
u16 g_UP_TimerCCRVal_H16[4] = {0};		// 各通道定时比较值高16位

u16 g_UP_TempCCRVal_L16[4] = {0};		// 各通道临时比较值低16位
u16 g_UP_TempCCRVal_H16[4] = {0};		// 各通道临时比较值高16位

int q;	// 通用计数器，当前未使用

// 定时器参数初始化(空函数，预留接口)
void UP_Timer_InitParameters(void)
{

}

/**
  * @brief  初始化定时器3
  * @note   TIM3配置: 72分频→1us计数, 向上计数模式, 周期20000(20ms)
  *         4个捕获比较通道可选使能, 更新中断始终使能
  */
void UP_Timer_Init(void)
{
	// TIM3的4个通道可配置为4个定时中断
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
	TIM_OCInitTypeDef  TIM_OCInitStructure;

	UP_Timer_InitParameters();

//	if(!g_UP_bTimerIT[0] && !g_UP_bTimerIT[1] && !g_UP_bTimerIT[2] && !g_UP_bTimerIT[3])
//		return;
	// 使能TIM3时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	
	// 配置TIM3时基参数
	// 重置TIM3
	TIM_DeInit(TIM3);
	TIM_TimeBaseStructure.TIM_Prescaler = 71;						// 72分频, 1us计数
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;		// 向上计数
	TIM_TimeBaseStructure.TIM_Period = 19999;						// 0~19999，共20000us(20ms)
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStructure.TIM_RepetitionCounter = 0x0;
	TIM_TimeBaseInit(TIM3,&TIM_TimeBaseStructure);

	// 配置输出比较通道
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_Inactive;       	// 匹配时输出无效电平
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;		// 有效电平为高

	TIM_OCInitStructure.TIM_Pulse = g_UP_iTimerTime[0]>65535?65535:g_UP_iTimerTime[0]; 	// 比较值
	if(g_UP_bTimerIT[0]) 
		TIM_OC1Init(TIM3,&TIM_OCInitStructure);							// 通道1				
	TIM_OCInitStructure.TIM_Pulse = g_UP_iTimerTime[1]>65535?65535:g_UP_iTimerTime[1]; 	// 比较值
	if(g_UP_bTimerIT[1]) 
		TIM_OC2Init(TIM3,&TIM_OCInitStructure); 						// 通道2
	TIM_OCInitStructure.TIM_Pulse = g_UP_iTimerTime[2]>65535?65535:g_UP_iTimerTime[2]; 	// 比较值
	if(g_UP_bTimerIT[2]) 
		TIM_OC3Init(TIM3,&TIM_OCInitStructure); 						// 通道3
	TIM_OCInitStructure.TIM_Pulse = g_UP_iTimerTime[3]>65535?65535:g_UP_iTimerTime[3]; 	// 比较值
	if(g_UP_bTimerIT[3]) 
		TIM_OC4Init(TIM3,&TIM_OCInitStructure); 						// 通道4

	// 清除所有中断标志
	TIM_ClearITPendingBit(TIM3, TIM_IT_CC1 | TIM_IT_CC2 | TIM_IT_CC3 | TIM_IT_CC4 | TIM_IT_Update);

	// 使能各通道中断
	if(g_UP_bTimerIT[0]) 
		TIM_ITConfig(TIM3, TIM_IT_CC1, ENABLE);
	if(g_UP_bTimerIT[1]) 
		TIM_ITConfig(TIM3, TIM_IT_CC2, ENABLE);
	if(g_UP_bTimerIT[2]) 
		TIM_ITConfig(TIM3, TIM_IT_CC3, ENABLE);
	if(g_UP_bTimerIT[3]) 
		TIM_ITConfig(TIM3, TIM_IT_CC4, ENABLE);	  
	TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
	// 使能TIM3
	TIM_Cmd(TIM3,ENABLE);
}

/**
  * @brief  TIM3中断处理函数
  * @note   在UP_it.c的TIM3_IRQHandler()中被调用
  *         更新中断(20ms): 执行传感器扫描、边缘检测、敌人检测
  *         捕获比较通道1~4: 执行用户注册的定时回调
  */
void UP_Timer_Pro(void)
{
	// 更新中断(20ms周期)
	if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
	{
		/*
		 * 电机PI必须保持固定20ms周期，即使状态机正在执行阻塞延时，
		 * 或stage_scan_flag暂时关闭，也持续读取编码器并刷新PWM。
		 */
		App_Motor_Proc();

		if(stage_scan_flag)
		{
			scan(); // 读取所有16个传感器的最新值
			edge_detect();  // 更新边缘危险标志位 edge_flag

			/* 敌人与边缘必须同周期更新，才能可靠判断两者同时出现 */
			if(enemy_scan_flag)
				enemy_detect();
			else
				fight_flag = 0;
		}
		else
		{
			/* 禁止扫描期间不保留旧检测结果 */
			edge_flag = 0;
			fight_flag = 0;
		}
		  
			
		TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
	}
	// 捕获比较通道1中断
	else if (TIM_GetITStatus(TIM3, TIM_IT_CC1) != RESET)
	{
	    TIM_ClearITPendingBit(TIM3, TIM_IT_CC1 );
		if(g_UP_TempCCRVal_H16[0] == 0 && g_UP_TempCCRVal_L16[0] == 0)
		{
			g_UP_TempCCRVal_L16[0] = g_UP_TimerCCRVal_L16[0];
			g_UP_TempCCRVal_H16[0] = g_UP_TimerCCRVal_H16[0];
			if(g_UP_Timer0ITAddress)
				(*((void(*)(u8))g_UP_Timer0ITAddress))(TIMER_CHANNEL0);
		}
		if(g_UP_TempCCRVal_H16[0] != 0)
		{
			TIM3->CCR1 += 65535;
			g_UP_TempCCRVal_H16[0]--;
		}
		else if(g_UP_TempCCRVal_L16[0] != 0)
		{
			TIM3->CCR1 += g_UP_TempCCRVal_L16[0];
			g_UP_TempCCRVal_L16[0] = 0;
		}
	}
	// 捕获比较通道2中断
	else if (TIM_GetITStatus(TIM3, TIM_IT_CC2) != RESET)
	{
	    TIM_ClearITPendingBit(TIM3, TIM_IT_CC2);
		if(g_UP_TempCCRVal_H16[1] == 0 && g_UP_TempCCRVal_L16[1] == 0)
		{
			g_UP_TempCCRVal_L16[1] = g_UP_TimerCCRVal_L16[1];
			g_UP_TempCCRVal_H16[1] = g_UP_TimerCCRVal_H16[1];
			if(g_UP_Timer1ITAddress)
				(*((void(*)(u8))g_UP_Timer1ITAddress))(TIMER_CHANNEL1);
		}
		if(g_UP_TempCCRVal_H16[1] != 0)
		{
			TIM3->CCR2 += 65535;
			g_UP_TempCCRVal_H16[1]--;
		}
		else if(g_UP_TempCCRVal_L16[1] != 0)
		{
			TIM3->CCR2 += g_UP_TempCCRVal_L16[1];
			g_UP_TempCCRVal_L16[1] = 0;
		}
	}
	// 捕获比较通道3中断
	else if (TIM_GetITStatus(TIM3, TIM_IT_CC3) != RESET)
	{
	    TIM_ClearITPendingBit(TIM3, TIM_IT_CC3);
		if(g_UP_TempCCRVal_H16[2] == 0 && g_UP_TempCCRVal_L16[2] == 0)
		{
			g_UP_TempCCRVal_L16[2] = g_UP_TimerCCRVal_L16[2];
			g_UP_TempCCRVal_H16[2] = g_UP_TimerCCRVal_H16[2];
			if(g_UP_Timer2ITAddress)
				(*((void(*)(u8))g_UP_Timer2ITAddress))(TIMER_CHANNEL2);
		}
		if(g_UP_TempCCRVal_H16[2] != 0)
		{
			TIM3->CCR3 += 65535;
			g_UP_TempCCRVal_H16[2]--;
		}
		else if(g_UP_TempCCRVal_L16[2] != 0)
		{
			TIM3->CCR3 += g_UP_TempCCRVal_L16[2];
			g_UP_TempCCRVal_L16[2] = 0;
		}
	}
	// 捕获比较通道4中断
	else if (TIM_GetITStatus(TIM3, TIM_IT_CC4) != RESET)
	{
	    TIM_ClearITPendingBit(TIM3, TIM_IT_CC4);
		if(g_UP_TempCCRVal_H16[3] == 0 && g_UP_TempCCRVal_L16[3] == 0)
		{
			g_UP_TempCCRVal_L16[3] = g_UP_TimerCCRVal_L16[3];
			g_UP_TempCCRVal_H16[3] = g_UP_TimerCCRVal_H16[3];
			if(g_UP_Timer3ITAddress)
				(*((void(*)(u8))g_UP_Timer3ITAddress))(TIMER_CHANNEL3);
		}
		if(g_UP_TempCCRVal_H16[3] != 0)
		{
			TIM3->CCR4 += 65535;
			g_UP_TempCCRVal_H16[3]--;
		}
		else if(g_UP_TempCCRVal_L16[3] != 0)
		{
			TIM3->CCR4 += g_UP_TempCCRVal_L16[3];
			g_UP_TempCCRVal_L16[3] = 0;
		}
	}
}

/**
  * @brief  使能定时器通道中断
  * @param  TimerChannel  通道号(0~3)
  * @param  Time_us       定时周期(单位:us)
  */
void UP_Timer_EnableIT(u32 TimerChannel, u32 Time_us)
{
	if(TimerChannel > 3 || Time_us == 0)
		return;
	g_UP_bTimerIT[TimerChannel] = TRUE;
	g_UP_iTimerTime[TimerChannel] = Time_us;
	g_UP_TempCCRVal_L16[TimerChannel] = g_UP_TimerCCRVal_L16[TimerChannel] = Time_us;
	g_UP_TempCCRVal_H16[TimerChannel] = g_UP_TimerCCRVal_H16[TimerChannel] = Time_us>>16;
}

/**
  * @brief  禁用定时器通道中断
  * @param  TimerChannel  通道号(0~3)
  */
void UP_Timer_DisableIT(u32 TimerChannel)
{
	if(TimerChannel > 3)
		return;
	g_UP_bTimerIT[TimerChannel] = FALSE;
	// 关闭对应通道中断
	if(!g_UP_bTimerIT[0]) 
		TIM_ITConfig(TIM3, TIM_IT_CC1, DISABLE);
	if(!g_UP_bTimerIT[1]) 
		TIM_ITConfig(TIM3, TIM_IT_CC2, DISABLE);
	if(!g_UP_bTimerIT[2]) 
		TIM_ITConfig(TIM3, TIM_IT_CC3, DISABLE);
	if(!g_UP_bTimerIT[3]) 
		TIM_ITConfig(TIM3, TIM_IT_CC4, DISABLE);	
}

/**
  * @brief  设置定时器通道中断回调函数
  * @param  channel            通道号(0~3)
  * @param  ApplicationAddress 回调函数指针
  */
void UP_Timer_SetHadler(u32 channel,void (*ApplicationAddress)(u32))
{
	if(ApplicationAddress != 0)
	{
		//g_UP_TimerITAddress = (u32)ApplicationAddress;
		switch(channel)
		{
			case 0:
				g_UP_Timer0ITAddress = (u32)ApplicationAddress;
				break;
			case 1:
				g_UP_Timer1ITAddress = (u32)ApplicationAddress;
				break;		
			case 2:
				g_UP_Timer2ITAddress = (u32)ApplicationAddress;
				break;
			case 3:
				g_UP_Timer3ITAddress = (u32)ApplicationAddress;
				break;
			default:
				break;
		}
		
	}
}

/**
  * @brief  获取定时器累计计数值(32位)
  * @retval 当前计数值(单位:us)
  */
u32 UP_Timer_GetCount(void)
{
	return (g_UP_iTimerCount+TIM3->CNT);
}

/**
  * @brief  清零定时器累计计数
  */
void UP_Timer_CleanCount(void)
{
	g_UP_iTimerCount = 0;
	TIM3->CNT = 0;
}
														
//q++;
//		if(q>2000)
//		{
//			q = 0;
//		}
//		if(q%2 == 0)
//		{
//			Jiance();// 传感器检测
//			nStage = Stage();				// 检测是否在台上
//		}
//		if(q%4 == 1)
//		{
//			nStage = Stage();				// 检测是否在台上
//			if(nStage == 1)
//			{
//				nEdge = Edge(); 			// 边缘检测
//				if(((nEdge > 0)&&(nEdge < 10)))
//				{
//					if(((FD_houzuo_last != FD_houzuo)||(FD_houzuo_last != FD_houzuo))&&((FD_houzuo == 1)||(FD_houyou == 1)))
//					{	
//						move(1000,1000);
//						move(0,0);
//						move(0,0);
//					}
//					if((FD_qianzuo_last != FD_qianzuo)||(FD_qianyou_last != FD_qianyou)&&((FD_qianzuo == 1)||(FD_qianyou == 1)))
//					{	
//						move(-1000,-1000);
//						move(0,0);
//						move(0,0);
//					}
//				}
//				nEnemy = Enemy();			// 敌人检测
//			}
//			if(nStage == 0)
//			{
//				nFence = Fence();			// 台下方向对准
//			}
//		}
//		if(q%4 == 3)
//		{
//			/* 当没有边缘且检测到敌人时,调整方向朝向敌人-1,否则速度设为0 */
//			if(nEdge == 0)
//			{
//				if(nEnemy > 0)
//				{
//					nEnemyword = Enemyword(); // 敌人方位文字
//					Adjust_to_enmey();				// 调整朝向敌人
//				}
//			}
//			
//		}
