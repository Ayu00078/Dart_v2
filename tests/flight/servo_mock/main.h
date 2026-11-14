#ifndef MOCK_MAIN_H
#define MOCK_MAIN_H
#include "servo_control.h"
#define HAL_OK 0
#define HAL_ERROR 1
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
uint32_t HAL_GetTick(void);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer,unsigned int channel);
#define __HAL_TIM_SET_COMPARE(timer,ch,value) ((timer)->channel[(ch)]=(value))
#endif