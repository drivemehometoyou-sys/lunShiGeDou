#include "delay.h"

/* Cortex-M3 DWT寄存器；当前工程使用的旧版CMSIS未提供对应结构体定义。 */
#define DEMCR_REGISTER       (*((volatile uint32_t *)0xE000EDFCU))
#define DWT_CTRL_REGISTER    (*((volatile uint32_t *)0xE0001000U))
#define DWT_CYCCNT_REGISTER  (*((volatile uint32_t *)0xE0001004U))
#define DEMCR_TRCENA         (1U << 24)
#define DWT_CYCCNTENA        (1U << 0)

static uint8_t delay_initialized_flag = 0;
static uint32_t cycles_per_us = 1;
static volatile uint32_t dwt_last_count = 0;
static volatile uint64_t dwt_high_count = 0;

/**
 * @brief  初始化编码器测速使用的CPU周期计数器
 * @note   DWT是Cortex-M3内核资源，不占用SysTick、TIM2、TIM3或PWM定时器。
 */
void Delay_Init(void)
{
	uint32_t primask;

	if (delay_initialized_flag)
		return;

	primask = __get_PRIMASK();
	__disable_irq();

	DEMCR_REGISTER |= DEMCR_TRCENA;
	DWT_CYCCNT_REGISTER = 0;
	DWT_CTRL_REGISTER |= DWT_CYCCNTENA;

	cycles_per_us = SystemCoreClock / 1000000U;
	if (cycles_per_us == 0U)
		cycles_per_us = 1U;

	dwt_last_count = 0;
	dwt_high_count = 0;
	delay_initialized_flag = 1;

	if (!primask)
		__enable_irq();
}

/**
 * @brief  获取自初始化以来的微秒时间
 * @retval 单调递增时间，单位us
 */
uint64_t GetUs(void)
{
	uint32_t primask;
	uint32_t current_count;
	uint64_t total_cycles;

	Delay_Init();

	primask = __get_PRIMASK();
	__disable_irq();
	current_count = DWT_CYCCNT_REGISTER;

	/* 72MHz下DWT约59.6秒回绕一次，扩展为64位累计周期。 */
	if (current_count < dwt_last_count)
		dwt_high_count += (1ULL << 32);

	dwt_last_count = current_count;
	total_cycles = dwt_high_count + current_count;
	if (!primask)
		__enable_irq();

	return total_cycles / cycles_per_us;
}
