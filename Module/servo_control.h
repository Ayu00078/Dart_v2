#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "servo_limits.h"
#include "tim.h"

/* 舵机输出采用 pending -> queued -> applied 的整帧双缓冲提交。 */
/* 初始化转换参数并把四路影子值置于各自中点（trim_us）；尚未开始产生 PWM。 */
void ServoControl_Init(const ServoConfig *config);
/* 开启 TIM2/TIM3 四路 PWM 与 TIM2 帧边界中断；部分失败由调用方统一停机。 */
uint8_t ServoControl_Start(void);
/* 台架单路脉宽入口：按该位置的脉宽范围与配置反解后的机械角界限检查。 */
uint8_t ServoControl_SetPulse(ServoPosition position, uint16_t pulse_us);
/* 接收四路舵角（弧度），完整校验后排队等待下一帧同步提交。 */
uint8_t ServoControl_Publish(const float fin_rad[SERVO_COUNT]);
/* F3 初始姿态整帧入口：四路绝对脉宽（微秒，不随中点变化），逐路钳位到该路软件范围后
 * 一次性排队，下一次 TIM2 帧边界随整帧生效；停输出或参数为空时返回 0 且不改状态。 */
uint8_t ServoControl_PublishPulseUS(const uint32_t pulse_us[SERVO_COUNT]);
/* 停止全部四个 PWM 通道并锁住后续发布；返回 HAL 通道停止结果。 */
uint8_t ServoControl_Stop(void);
/* TIM2 更新中断调用：确认上一帧已生效，再提交新排队帧。 */
void ServoControl_OnFrameStart(void);
/* 原子读取实际提交脉宽以及可选帧号/提交时刻。 */
void ServoControl_GetApplied(uint16_t pulse_us[SERVO_COUNT], uint32_t *frame_sequence,
                             uint32_t *commit_tick_ms);

#endif
