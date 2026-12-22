#ifndef FLIGHT_MATH_H
#define FLIGHT_MATH_H

#include "flight_types.h"

/* 纯数学工具，不依赖 HAL；用于主机测试和 STM32 控制核心共用。 */
/* 对 NaN、正无穷和负无穷返回 0。 */
uint8_t FlightMath_IsFinite(float value);
/* 返回三维欧氏长度 sqrt(x²+y²+z²)。 */
float FlightMath_VecNorm(FlightVec3 v);
/* 原地归一化；零长度和非有限输入返回失败。 */
uint8_t FlightMath_QuatNormalize(FlightQuat *q);
/* 检查列向量正交且 det=+1，排除缩放、剪切和镜像变换。 */
uint8_t FlightMath_IsRotationMatrix(const float m[3][3]);

#endif
