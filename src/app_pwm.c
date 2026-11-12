#include "app_pwm.h"
#include "math.h"

/*
 * 双路H桥接口分配（按本工程现有资源调整）：
 *   左侧：PWMA=PB6(TIM4_CH1)，AIN1=PD0，AIN2=PD1
 *   右侧：PWMB=PB7(TIM4_CH2)，BIN1=PD3，BIN2=PD4
 *   公共：STBY=PE0
 *
 * 左右每侧的两台370电机并联到同一个H桥通道，因此控制上仍是两路。
 */
#define MOTOR_PWM_PERIOD  3599U  // 72MHz/(3599+1)=20kHz

static void STBY_Pin_Init(void);
static void Motor_PWM_Timer_Init(void);
static void Motor_L_Init(void); // 左侧电机引脚初始化
static void Motor_R_Init(void); // 右侧电机引脚初始化

//
// @brief: 对双路H桥及两路PWM进行初始化
//
void App_PWM_Init(void)
{
	STBY_Pin_Init();
	Motor_PWM_Timer_Init();
	Motor_L_Init();
	Motor_R_Init();
}

//
// @brief: 控制电机驱动进入休眠状态或工作状态
// @param: on - 0：休眠；非0：工作
//
void App_PWM_Cmd(uint8_t on)
{
	if (on == 0)
		GPIO_WriteBit(GPIOE, GPIO_Pin_0, Bit_RESET);
	else
		GPIO_WriteBit(GPIOE, GPIO_Pin_0, Bit_SET);
}

//
// @brief: 设置左侧电机PWM占空比
// @param: Duty - 占空比，范围-100.0f到100.0f；符号代表方向
//
void App_PWM_Set_L(float Duty)
{
	float sign;
	uint16_t ccr;

	if (Duty < 0.0f)
		sign = -1.0f;
	else
		sign = 1.0f;
	Duty = fabsf(Duty);

	if (sign >= 0.0f)
	{
		GPIO_WriteBit(GPIOD, GPIO_Pin_0, Bit_RESET); // AIN1低电平
		GPIO_WriteBit(GPIOD, GPIO_Pin_1, Bit_SET);   // AIN2高电平
	}
	else
	{
		GPIO_WriteBit(GPIOD, GPIO_Pin_0, Bit_SET);   // AIN1高电平
		GPIO_WriteBit(GPIOD, GPIO_Pin_1, Bit_RESET); // AIN2低电平
	}

	ccr = (uint16_t)(Duty / 100.0f * MOTOR_PWM_PERIOD);
	TIM_SetCompare1(TIM4, ccr);
}

//
// @brief: 设置右侧电机PWM占空比
// @param: Duty - 占空比，范围-100.0f到100.0f；符号代表方向
//
void App_PWM_Set_R(float Duty)
{
	float sign;
	uint16_t ccr;

	if (Duty < 0.0f)
		sign = -1.0f;
	else
		sign = 1.0f;
	Duty = fabsf(Duty);

	if (sign >= 0.0f)
	{
		GPIO_WriteBit(GPIOD, GPIO_Pin_3, Bit_RESET); // BIN1低电平
		GPIO_WriteBit(GPIOD, GPIO_Pin_4, Bit_SET);   // BIN2高电平
	}
	else
	{
		GPIO_WriteBit(GPIOD, GPIO_Pin_3, Bit_SET);   // BIN1高电平
		GPIO_WriteBit(GPIOD, GPIO_Pin_4, Bit_RESET); // BIN2低电平
	}

	ccr = (uint16_t)(Duty / 100.0f * MOTOR_PWM_PERIOD);
	TIM_SetCompare2(TIM4, ccr);
}

//
// @brief: 初始化驱动器STBY引脚
//         PE0 - Out_PP
//
static void STBY_Pin_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOE, &GPIO_InitStruct);
	GPIO_WriteBit(GPIOE, GPIO_Pin_0, Bit_RESET);
}

//
// @brief: 初始化左右电机共用的TIM4时基，PWM频率为20kHz
//
static void Motor_PWM_Timer_Init(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBase_InitStruct = {0};

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
	TIM_DeInit(TIM4);
	TIM_TimeBase_InitStruct.TIM_Prescaler = 0;
	TIM_TimeBase_InitStruct.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBase_InitStruct.TIM_Period = MOTOR_PWM_PERIOD;
	TIM_TimeBase_InitStruct.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM4, &TIM_TimeBase_InitStruct);
	TIM_Cmd(TIM4, ENABLE);
}

//
// @brief: 初始化左侧电机方向引脚和PWM引脚
//         AIN1=PD0，AIN2=PD1，PWMA=PB6(TIM4_CH1)
//
static void Motor_L_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	TIM_OCInitTypeDef TIM_OCInitStruct = {0};

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD |
		RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOD, &GPIO_InitStruct);

	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_6;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStruct);

	TIM_OCInitStruct.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStruct.TIM_Pulse = 0;
	TIM_OCInitStruct.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStruct.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OC1Init(TIM4, &TIM_OCInitStruct);
	TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
}

//
// @brief: 初始化右侧电机方向引脚和PWM引脚
//         BIN1=PD3，BIN2=PD4，PWMB=PB7(TIM4_CH2)
//
static void Motor_R_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	TIM_OCInitTypeDef TIM_OCInitStruct = {0};

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD |
		RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOD, &GPIO_InitStruct);

	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_7;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStruct);

	TIM_OCInitStruct.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStruct.TIM_Pulse = 0;
	TIM_OCInitStruct.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStruct.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OC2Init(TIM4, &TIM_OCInitStruct);
	TIM_OC2PreloadConfig(TIM4, TIM_OCPreload_Enable);
	TIM_ARRPreloadConfig(TIM4, ENABLE);
}
