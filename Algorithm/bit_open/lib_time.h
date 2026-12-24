#ifndef BIT_OPEN_TIME_H
#define BIT_OPEN_TIME_H
/* Dart_v2：QEKF 的加速度二阶 IIR（Filter_IIRLowpassN）内部调用本接口取
 * 实测样本间隔；原占位返回 0 会使该低通永不递推。这里接到 HAL 的 1 ms 节拍，
 * 仅用于滤波历史的时间差；姿态/控制自身的 dt 仍由 IMU 的 DWT 实测值提供。 */
#include "main.h"
static inline float get_time_ms(void){return (float)HAL_GetTick();}
static inline float get_time_s(void){return (float)HAL_GetTick()*0.001f;}
#endif
