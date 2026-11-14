#include "flight_log_csv.h"
#include <math.h>
#include <stdio.h>

#define Q14_SCALE 16384.0f
#define RAD_TO_DEG_X10 572.95779513f

/* CSV 中角度/角速度/控制量均为定点缩放整数，具体倍率见协议文档。 */

static uint8_t EulerX10(const int16_t q14[4], long out[3])
{
  float w=(float)q14[0]/Q14_SCALE, x=(float)q14[1]/Q14_SCALE;
  float y=(float)q14[2]/Q14_SCALE, z=(float)q14[3]/Q14_SCALE;
  float norm=sqrtf(w*w+x*x+y*y+z*z), s;
  if(norm<0.5f || norm>1.5f) return 0U;
  w/=norm; x/=norm; y/=norm; z/=norm;
  s=2.0f*(w*y-z*x);
  if(s>1.0f) s=1.0f;
  if(s< -1.0f) s= -1.0f;
  out[0]=(long)(atan2f(2.0f*(w*x+y*z),1.0f-2.0f*(x*x+y*y))*RAD_TO_DEG_X10);
  out[1]=(long)(asinf(s)*RAD_TO_DEG_X10);
  out[2]=(long)(atan2f(2.0f*(w*z+x*y),1.0f-2.0f*(y*y+z*z))*RAD_TO_DEG_X10);
  return 1U;
}

uint8_t FlightLogCsv_FormatRow(const FlightLogRecord *record, uint16_t index,
                               uint32_t launch_time_us, char *output,
                               uint16_t capacity, uint16_t *length)
{
  long measured[3],reference[3]={0L,0L,0L};
  uint16_t state;
  int n;
  if(record==0 || output==0 || length==0 || capacity==0U ||
     !EulerX10(record->q_measured_q14,measured)) return 0U;
  state=(uint16_t)(record->state_flags&7U);
  if(state==FLIGHT_STATE_FLIGHT &&
     !EulerX10(record->q_reference_q14,reference)) return 0U;
  n=snprintf(output,capacity,
    "%u,%ld,%u,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
    (unsigned int)index,(long)((int32_t)(record->time_us-launch_time_us)/1000L),
    (unsigned int)state,measured[0],measured[1],measured[2],
    reference[0],reference[1],reference[2],
    (unsigned int)record->applied_pulse_us[0],(unsigned int)record->applied_pulse_us[1],
    (unsigned int)record->applied_pulse_us[2],(unsigned int)record->applied_pulse_us[3],
    (int)record->gyro_dps_x10[0],(int)record->gyro_dps_x10[1],
    (int)record->gyro_dps_x10[2],(int)record->nu_request_x10[0],
    (int)record->nu_request_x10[1],(int)record->nu_request_x10[2],
    (int)record->nu_applied_model_x10[0],(int)record->nu_applied_model_x10[1],
    (int)record->nu_applied_model_x10[2]);
  if(n<=0 || (uint32_t)n>=capacity) return 0U;
  *length=(uint16_t)n;
  return 1U;
}
