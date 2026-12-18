#include "flight_log_csv.h"
#include <stdio.h>

/* CSV values use compact fixed-point scales documented in usart2-protocol.md. */
uint8_t FlightLogCsv_FormatRow(const FlightLogRecord *r,uint16_t index,
                               uint32_t launch_time_us,char *out,
                               uint16_t capacity,uint16_t *length)
{
  int n;
  if(!r||!out||!length||capacity==0U) return 0U;
  n=snprintf(out,capacity,
    "%u,%ld,%lu,%u,%u,%u,%u,"
    "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,"
    "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,"
    "%u,%u,%u,%u,%u,%u,%u,%u\r\n",
    (unsigned int)index,(long)((int32_t)(r->time_us-launch_time_us)/1000L),
    (unsigned long)r->time_us,(unsigned int)r->imu_sequence_low,
    (unsigned int)r->control_dt_100us*100U,(unsigned int)r->state_flags,
    (unsigned int)r->error_code,
    (int)r->face_measured_deg_x10[0],(int)r->face_measured_deg_x10[1],(int)r->face_measured_deg_x10[2],
    (int)r->face_target_deg_x10[0],(int)r->face_target_deg_x10[1],(int)r->face_target_deg_x10[2],
    (int)r->control_error_x10[0],(int)r->control_error_x10[1],(int)r->control_error_x10[2],
    (int)r->control_output_x10[0],(int)r->control_output_x10[1],(int)r->control_output_x10[2],
    (int)r->gyro_dps_x10[0],(int)r->gyro_dps_x10[1],(int)r->gyro_dps_x10[2],
    (int)r->accel_mg[0],(int)r->accel_mg[1],(int)r->accel_mg[2],
    (int)r->fin_deg_x10[0],(int)r->fin_deg_x10[1],(int)r->fin_deg_x10[2],(int)r->fin_deg_x10[3],
    (unsigned int)r->applied_pulse_us[0],(unsigned int)r->applied_pulse_us[1],
    (unsigned int)r->applied_pulse_us[2],(unsigned int)r->applied_pulse_us[3],
    (unsigned int)r->fuzzy_kp_x100[0],(unsigned int)r->fuzzy_kp_x100[1],
    (unsigned int)r->fuzzy_kp_x100[2],(unsigned int)r->reserved);
  if(n<=0||(uint32_t)n>=capacity) return 0U;
  *length=(uint16_t)n;
  return 1U;
}
