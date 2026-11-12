#ifndef APP_PWM_H__
#define APP_PWM_H__

#include "stm32f10x.h"

void App_PWM_Init(void);
void App_PWM_Cmd(uint8_t on);
void App_PWM_Set_L(float Duty);
void App_PWM_Set_R(float Duty);

#endif
