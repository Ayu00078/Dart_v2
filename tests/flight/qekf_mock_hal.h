/* 仅 QEKF 主机测试使用：为生产 Module/imu_task.c 的 HAL_Delay 调用提供无阻塞替身。
 * 其余 HAL 类型/声明仍来自 tests/flight/runtime_mock/stm32f4xx_hal.h。 */
#ifndef DART_QEKF_MOCK_HAL_H
#define DART_QEKF_MOCK_HAL_H
#include "stm32f4xx_hal.h"
#ifndef GPIO_PIN_11
#define GPIO_PIN_11 11
#define GPIO_PIN_12 12
#endif
#ifndef HAL_Delay
#define HAL_Delay(ms) ((void)(ms))
#endif
#endif
