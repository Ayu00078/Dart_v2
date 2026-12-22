#ifndef FLIGHT_RUNTIME_H
#define FLIGHT_RUNTIME_H

#include "flight_types.h"

/* 输出状态单独跟踪，不能仅凭状态机进入结束态就断言硬件已经停波。 */
typedef enum
{
  PWM_NOT_STARTED,
  PWM_STARTED,
  PWM_STOPPED,
  PWM_STOP_FAILED
} PwmState;

/* 装载配置、安装变换、日志与控制器；只有通过标定门控才尝试启动 PWM。 */
void Flight_Init(void);
/* 用当前毫秒时刻推进状态机、控制计算和日志节拍。 */
void Flight_Run(uint32_t now);
/* 致命错误路径：请求停机并进入故障处理。 */
void Flight_Fatal(void);
/* 对当前舵机输出发出幂等停止请求，并保存 HAL 的结果。 */
void Flight_StopOutput(void);
/* 读取主循环维护的状态快照，不会主动刷新 IMU。 */
FlightStateCode Flight_State(void);
FlightError Flight_Error(void);
PwmState Flight_PwmState(void);
uint8_t Flight_ConfigValid(void);
uint32_t Flight_Fingerprint(void);
/* 从安全待机态开始等待发射；这里只布防，不立即改变舵面。 */
uint8_t Flight_Arm(uint32_t now);
/* 取消等待，或经统一结束路径结束当前飞行。 */
uint8_t Flight_Disarm(void);
/* 仅在台架状态且配置有效时接受单路脉宽。 */
uint8_t Flight_BenchPulse(ServoPosition position, uint16_t pulse_us);

#endif
