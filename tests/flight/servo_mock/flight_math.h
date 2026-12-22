/* 给舵机模块提供有限浮点检查，实际调用 C 数学库的 isfinite。 */
#ifndef MOCK_FLIGHT_MATH_H
#define MOCK_FLIGHT_MATH_H
#include <math.h>
static int FlightMath_IsFinite(float v) { return isfinite(v); }
#endif
