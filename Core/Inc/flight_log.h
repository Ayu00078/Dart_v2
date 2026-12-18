#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include "flight_types.h"

/* 224 main + 32 pretrigger records = 16 KiB total. */
#define FLIGHT_LOG_CAPACITY 224U
#define FLIGHT_LOG_PRETRIGGER 32U
#define FLIGHT_LOG_PERIOD_MS 25U

typedef struct
{
  uint32_t time_us;
  uint8_t imu_sequence_low;
  uint8_t control_dt_100us;
  uint8_t state_flags;
  uint8_t error_code;
  int16_t face_measured_deg_x10[3];
  int16_t face_target_deg_x10[3];
  int16_t control_error_x10[3];
  int16_t control_output_x10[3];
  int16_t gyro_dps_x10[3];
  int16_t accel_mg[3];
  int16_t fin_deg_x10[4];
  uint16_t applied_pulse_us[4];
  uint8_t fuzzy_kp_x100[3];
  uint8_t reserved;
} FlightLogRecord;

void FlightLog_Init(void);
void FlightLog_Clear(void);
void FlightLog_Trigger(void);
void FlightLog_Append(const FlightLogRecord *record);
void FlightLog_Freeze(uint8_t reason);
void FlightLog_SetLastError(uint8_t error);
uint16_t FlightLog_Count(void);
uint8_t FlightLog_IsFrozen(void);
uint8_t FlightLog_Get(uint16_t index,FlightLogRecord *record);
uint8_t FlightLog_SerializeRecord(uint16_t index,uint8_t bytes[64]);
uint32_t FlightLog_QuantizationClips(void);
void FlightLog_NoteQuantizationClip(void);

#endif
