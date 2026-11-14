#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "flight_config.h"
#include "tim.h"

/* 舵机输出采用 pending -> queued -> applied 的整帧双缓冲提交。 */
void ServoControl_Init(const FlightConfig *config);
uint8_t ServoControl_Publish(const float fin_rad[4]);
uint8_t ServoControl_Stop(void);
void ServoControl_OnFrameStart(void);
void ServoControl_GetApplied(uint16_t pulse_us[4],uint32_t *frame_sequence,
                             uint32_t *commit_tick_ms);

#endif
