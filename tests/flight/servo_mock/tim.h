/* 暴露测试所需的两个定时器句柄，分别承载 TIM2 与 TIM3 的舵机输出。 */
#ifndef MOCK_TIM_H
#define MOCK_TIM_H
#include "stm32f4xx_hal.h"
extern TIM_HandleTypeDef htim2,htim3;
#endif
