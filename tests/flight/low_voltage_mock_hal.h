/* 仅低电压保护主机测试使用：为 production Service/power.c 的 GPIO 调用补声明。 */
#ifndef DART_LOW_VOLTAGE_MOCK_HAL_H
#define DART_LOW_VOLTAGE_MOCK_HAL_H
#include "stm32f4xx_hal.h"
int HAL_GPIO_ReadPin(int port, int pin);
void HAL_GPIO_WritePin(int port, int pin, int state);
void HAL_Delay(uint32_t ms);
#endif
