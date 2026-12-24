/* 主机端最小 HAL 替身，只提供被生产模块引用的类型、常量与函数声明。 */
#ifndef RUNTIME_MOCK_HAL_H
#define RUNTIME_MOCK_HAL_H
#include <stdint.h>
typedef int HAL_StatusTypeDef,GPIO_PinState,SPI_HandleTypeDef,ADC_HandleTypeDef;
typedef struct { int Instance,RxState,ErrorCode; } UART_HandleTypeDef;
typedef struct { int Instance; unsigned compare[2]; } TIM_HandleTypeDef;
typedef struct { uint32_t CYCCNT; } HostDwt;
extern HostDwt host_dwt;
#define DWT (&host_dwt)
#define HAL_RCC_GetHCLKFreq() 100000000U
enum { HAL_OK,HAL_ERROR,HAL_BUSY,HAL_UART_STATE_BUSY_RX };
enum { GPIO_PIN_RESET,GPIO_PIN_SET,GPIOB,GPIO_PIN_0,GPIO_PIN_1 };
enum { TIM_CHANNEL_1,TIM_CHANNEL_2,TIM2,TIM2_IRQn,USART2,USART6 };
#define HAL_UART_ERROR_NONE 0
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(p) ((void)(p))
#define HAL_NVIC_SetPriority(a,b,c) ((void)0)
#define HAL_NVIC_EnableIRQ(a) ((void)0)
#define HAL_ADC_Start(a) HAL_ERROR
#define HAL_ADC_Stop(a) HAL_OK
#define HAL_ADC_PollForConversion(a,b) HAL_ERROR
#define HAL_ADC_GetValue(a) 0U
#define __HAL_TIM_SET_COMPARE mock_compare
void mock_compare(TIM_HandleTypeDef *,int,unsigned);
uint32_t HAL_GetTick(void);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *,int);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *,int);
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
#endif
