#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H
#include <stdint.h>
typedef struct { float servo_trim_us[4],servo_direction[4],servo_us_per_rad_pos[4],servo_us_per_rad_neg[4]; } FlightConfig;
typedef struct { unsigned int channel[2]; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim2,htim3;
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
void ServoControl_Init(const FlightConfig *config);
uint8_t ServoControl_Publish(const float fin_rad[4]);
uint8_t ServoControl_Stop(void);
void ServoControl_OnFrameStart(void);
void ServoControl_GetApplied(uint16_t pulse_us[4],uint32_t *frame_sequence,uint32_t *commit_tick_ms);
#endif