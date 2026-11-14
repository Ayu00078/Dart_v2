#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include "flight_types.h"

#define FLIGHT_LOG_CAPACITY 1024U
#define FLIGHT_LOG_PRETRIGGER 100U

typedef struct
{
  uint32_t time_us;
  uint16_t imu_sequence_low;
  uint16_t control_dt_us;
  int16_t q_measured_q14[4];
  int16_t q_reference_q14[4];
  int16_t gyro_dps_x10[3];
  int16_t accel_mg[3];
  uint16_t applied_pulse_us[4];
  int16_t omega_sp_dps_x10[3];
  int16_t nu_request_x10[3];
  int16_t nu_applied_model_x10[3];
  uint16_t state_flags;
} FlightLogRecord;

void FlightLog_Init(void);
void FlightLog_Clear(void);
void FlightLog_Trigger(void);
void FlightLog_Append(const FlightLogRecord *record);
void FlightLog_Freeze(uint8_t reason);
uint16_t FlightLog_Count(void);
uint8_t FlightLog_IsFrozen(void);
uint8_t FlightLog_Get(uint16_t index,FlightLogRecord *record);
uint8_t FlightLog_SerializeRecord(uint16_t index,uint8_t bytes[64]);
uint32_t FlightLog_QuantizationClips(void);
void FlightLog_NoteQuantizationClip(void);

#endif
