#include "app_encoder.h"
#include "delay.h"
#include "UP_Exti.h"

/* 200ms没有新的编码器边沿时，认为电机已经停止。 */
#define ENCODER_STOP_TIMEOUT_US  200000ULL

static volatile int64_t encoder_l = 0;       // 左侧电机编码器累计计数
static volatile int64_t encoder_r = 0;       // 右侧电机编码器累计计数
static volatile int8_t direction_l = 0;      // 左侧方向：1正转，-1反转，±2表示刚换向
static volatile int8_t direction_r = 0;      // 右侧方向：1正转，-1反转，±2表示刚换向
static volatile uint64_t t0_l = 0, t1_l = 0; // 左编码器最近两次边沿时刻，单位us
static volatile uint64_t t0_r = 0, t1_r = 0; // 右编码器最近两次边沿时刻，单位us

static void Encoder_L_Init(void); // 左侧电机编码器初始化
static void Encoder_R_Init(void); // 右侧电机编码器初始化
static void App_Encoder_EXTI_Handler(uint32_t channel);

//
// @brief: 初始化编码器模块
//
void App_Encoder_Init(void)
{
	Delay_Init();
	UP_Exti_SetHadler(App_Encoder_EXTI_Handler);
	Encoder_L_Init();
	Encoder_R_Init();
}

//
// @brief: 读取左侧输出轴累计旋转角度，单位：度
//
float App_Encoder_GetPos_L(void)
{
	int64_t encoder_copy;
	uint32_t primask = __get_PRIMASK();

	/* 64位变量在32位Cortex-M3上需要完整复制后再参与计算。 */
	__disable_irq();
	encoder_copy = encoder_l;
	if (!primask)
		__enable_irq();

	return encoder_copy / 22.0f / (30613.0f / 1500.0f) * 360.0f;
	/*
	 * encoder_copy / 22：换算为电机轴转数；
	 * 再除以减速比30613/1500：换算为输出轴转数；
	 * 最后乘360：换算为输出轴角度。
	 */
}

//
// @brief: 读取右侧输出轴累计旋转角度，单位：度
//
float App_Encoder_GetPos_R(void)
{
	int64_t encoder_copy;
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	encoder_copy = encoder_r;
	if (!primask)
		__enable_irq();

	return encoder_copy / 22.0f / (30613.0f / 1500.0f) * 360.0f;
}

//
// @brief: 读取左侧输出轴角速度，单位：rad/s
// @note : 使用T法，根据相邻两次编码器边沿之间的时间计算速度。
//
float App_Encoder_GetSpeed_L(void)
{
	int8_t direction_copy;
	uint64_t t0_copy;
	uint64_t t1_copy;
	uint64_t now;
	float T;
	uint32_t primask = __get_PRIMASK();

	/* 防止复制64位时间变量时被编码器中断打断。 */
	__disable_irq();
	direction_copy = direction_l;
	t0_copy = t0_l;
	t1_copy = t1_l;
	if (!primask)
		__enable_irq();

	/* 刚换向或尚未取得两个有效边沿时，本次速度暂记为0。 */
	if (direction_copy == 2 || direction_copy == -2 ||
		direction_copy == 0 || t0_copy == 0 || t1_copy == 0)
	{
		return 0.0f;
	}

	now = GetUs();
	if (now - t0_copy >= ENCODER_STOP_TIMEOUT_US)
		return 0.0f;

	/*
	 * 匀速时使用最近两个边沿的周期；减速而尚未等到新边沿时，
	 * 使用“当前时刻-最近边沿”的时间，使估算速度逐渐下降。
	 */
	if (t0_copy - t1_copy > now - t0_copy)
		T = (t0_copy - t1_copy) * 1.0e-6f;
	else
		T = (now - t0_copy) * 1.0e-6f;

	return direction_copy / T / 22.0f /
		(30613.0f / 1500.0f) * 6.2831853f;
}

//
// @brief: 读取右侧输出轴角速度，单位：rad/s
// @note : 算法与左侧完全相同。
//
float App_Encoder_GetSpeed_R(void)
{
	int8_t direction_copy;
	uint64_t t0_copy;
	uint64_t t1_copy;
	uint64_t now;
	float T;
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	direction_copy = direction_r;
	t0_copy = t0_r;
	t1_copy = t1_r;
	if (!primask)
		__enable_irq();

	if (direction_copy == 2 || direction_copy == -2 ||
		direction_copy == 0 || t0_copy == 0 || t1_copy == 0)
	{
		return 0.0f;
	}

	now = GetUs();
	if (now - t0_copy >= ENCODER_STOP_TIMEOUT_US)
		return 0.0f;

	if (t0_copy - t1_copy > now - t0_copy)
		T = (t0_copy - t1_copy) * 1.0e-6f;
	else
		T = (now - t0_copy) * 1.0e-6f;

	return direction_copy / T / 22.0f /
		(30613.0f / 1500.0f) * 6.2831853f;
}

//
// @brief: 左侧电机编码器初始化
//         PB14=A相，双边沿触发EXTI14；PB15=B相，只用于判断方向。
//
static void Encoder_L_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	EXTI_InitTypeDef EXTI_InitStruct = {0};
	NVIC_InitTypeDef NVIC_InitStruct = {0};

	/* 初始化GPIO：PB14、PB15配置为上拉输入。 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_Init(GPIOB, &GPIO_InitStruct);

	/* 初始化EXTI14，只让A相的上升沿和下降沿产生中断。 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource14);
	EXTI_ClearITPendingBit(EXTI_Line14);
	EXTI_InitStruct.EXTI_Line = EXTI_Line14;
	EXTI_InitStruct.EXTI_Mode = EXTI_Mode_Interrupt;
	EXTI_InitStruct.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
	EXTI_InitStruct.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStruct);

	/* EXTI10~15共用同一个NVIC中断入口。 */
	NVIC_InitStruct.NVIC_IRQChannel = EXTI15_10_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStruct);
}

//
// @brief: 右侧电机编码器初始化
//         PB3=A相，双边沿触发EXTI3；PB4=B相，只用于判断方向。
//
static void Encoder_R_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	EXTI_InitTypeDef EXTI_InitStruct = {0};
	NVIC_InitTypeDef NVIC_InitStruct = {0};

	/* PB3默认是JTAG引脚，关闭JTAG后将其作为普通GPIO，SWD仍可使用。 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

	/* 初始化GPIO：PB3、PB4配置为上拉输入。 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4;
	GPIO_Init(GPIOB, &GPIO_InitStruct);

	/* 初始化EXTI3，只让A相的上升沿和下降沿产生中断。 */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource3);
	EXTI_ClearITPendingBit(EXTI_Line3);
	EXTI_InitStruct.EXTI_Line = EXTI_Line3;
	EXTI_InitStruct.EXTI_Mode = EXTI_Mode_Interrupt;
	EXTI_InitStruct.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
	EXTI_InitStruct.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStruct);

	NVIC_InitStruct.NVIC_IRQChannel = EXTI3_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStruct);
}

//
// @brief: 编码器外部中断处理函数
// @note : 本工程的真实IRQ入口位于UP_it.c，这里由其统一转发调用。
//
static void App_Encoder_EXTI_Handler(uint32_t channel)
{
	uint8_t a;
	uint8_t b;

	if (channel == EXTI_Line14)
	{
		/* 记录左编码器最近两次A相边沿的时间。 */
		t1_l = t0_l;
		t0_l = GetUs();

		a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14);
		b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15);

		if ((a == Bit_SET && b == Bit_RESET) ||
			(a == Bit_RESET && b == Bit_SET))
		{
			encoder_l--;
			if (direction_l > 0)
				direction_l = -2; // 由正转切换为反转，丢弃一次测速结果
			else
				direction_l = -1;
		}
		else
		{
			encoder_l++;
			if (direction_l < 0)
				direction_l = 2;  // 由反转切换为正转，丢弃一次测速结果
			else
				direction_l = 1;
		}
	}
	else if (channel == EXTI_Line3)
	{
		/* 记录右编码器最近两次A相边沿的时间。 */
		t1_r = t0_r;
		t0_r = GetUs();

		a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
		b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);

		if ((a == Bit_SET && b == Bit_RESET) ||
			(a == Bit_RESET && b == Bit_SET))
		{
			encoder_r++;
			if (direction_r < 0)
				direction_r = 2;
			else
				direction_r = 1;
		}
		else
		{
			encoder_r--;
			if (direction_r > 0)
				direction_r = -2;
			else
				direction_r = -1;
		}
	}
}
