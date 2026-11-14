#ifndef MOCK_FLIGHT_MATH_H
#define MOCK_FLIGHT_MATH_H
#include <math.h>
static int FlightMath_IsFinite(float v) { return isfinite(v); }
#endif