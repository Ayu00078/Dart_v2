#ifndef BIT_OPEN_TIME_H
#define BIT_OPEN_TIME_H
/* 原平台时间接口的占位实现。当前被编译的控制路径不依靠此时钟推进，
 * 实际 dt 由 IMU 样本提供；若启用调用方，必须重新实现并验证。 */
static inline float get_time_ms(void){return 0.0f;}
static inline float get_time_s(void){return 0.0f;}
#endif
