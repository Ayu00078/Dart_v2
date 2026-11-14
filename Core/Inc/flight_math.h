#ifndef FLIGHT_MATH_H
#define FLIGHT_MATH_H

#include "flight_types.h"

/* 纯数学工具，不依赖 HAL；用于主机测试和 STM32 控制核心共用。 */
uint8_t FlightMath_IsFinite(float value);
float FlightMath_Clamp(float value, float low, float high);
float FlightMath_VecNorm(FlightVec3 v);
FlightVec3 FlightMath_VecAdd(FlightVec3 a, FlightVec3 b);
FlightVec3 FlightMath_VecScale(FlightVec3 v, float scale);
FlightVec3 FlightMath_VecCross(FlightVec3 a, FlightVec3 b);
FlightQuat FlightMath_QuatMultiply(FlightQuat a, FlightQuat b);
FlightQuat FlightMath_QuatConjugate(FlightQuat q);
uint8_t FlightMath_QuatNormalize(FlightQuat *q);
FlightQuat FlightMath_QuatExp(FlightVec3 rotation_rad);
uint8_t FlightMath_QuatLog(FlightQuat q, FlightVec3 *rotation_rad,
                           FlightVec3 preferred_axis);
/* 用四元数旋转向量；可用于后续显式计算机头方向向量。 */
FlightVec3 FlightMath_QuatRotate(FlightQuat q, FlightVec3 v);
FlightQuat FlightMath_QuatZYX(float yaw, float pitch, float roll);
uint8_t FlightMath_IsRotationMatrix(const float m[3][3]);

#endif
