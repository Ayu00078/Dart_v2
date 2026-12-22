/* 舵机停止故障测试用 HAL 替身；channel 数组模拟定时器 PWM 比较通道。 */
#ifndef RUNTIME_MOCK_HAL_H
#define RUNTIME_MOCK_HAL_H
#include <stdint.h>
typedef int HAL_StatusTypeDef;
typedef int GPIO_PinState;
typedef struct { int Instance; unsigned int channel[2]; } TIM_HandleTypeDef;
enum { HAL_OK, HAL_ERROR, TIM2_IRQn };
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
void HAL_NVIC_SetPriority(unsigned int,unsigned int,unsigned int);
void HAL_NVIC_EnableIRQ(unsigned int);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *,unsigned int);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *,unsigned int);
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
uint32_t HAL_GetTick(void);
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->channel[(c)]=(v))
#endif
