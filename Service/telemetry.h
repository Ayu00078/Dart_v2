#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "flight_types.h"
#include "bit_open_control.h"

void Telemetry_Init(void);
void Telemetry_Toggle(void);
void Telemetry_Debug(uint32_t now, FlightStateCode state, uint8_t pwm_active);
void Telemetry_OpenMV(void);
/* 记录实际已提交的 PWM；控制结果无效时不沿用上一轮的控制量。 */
void Telemetry_Record(const IMU_Sample *sample, FlightStateCode state, FlightError error,
                      const BitOpenControl *controller, uint8_t valid);

#endif
