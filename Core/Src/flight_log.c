#include "flight_log.h"
#include <string.h>

typedef char FlightLogRecordMustBe64Bytes[(sizeof(FlightLogRecord)==64U)?1:-1];

static FlightLogRecord records[FLIGHT_LOG_CAPACITY];
static FlightLogRecord pretrigger[FLIGHT_LOG_PRETRIGGER];
static uint16_t count;
static uint16_t head;
static uint8_t triggered;
static uint8_t frozen;
static uint8_t freeze_reason;
static uint32_t quantization_clips;

/* 日志先写入触发前环形缓存；触发后转为线性记录，冻结后只读。 */

void FlightLog_Init(void) { FlightLog_Clear(); }

void FlightLog_Clear(void)
{
  count=0U; head=0U; triggered=0U; frozen=0U; freeze_reason=0U;
  quantization_clips=0UL;
}

void FlightLog_Trigger(void)
{
  uint16_t i,oldest;
  if(triggered||frozen) return;
  oldest=(count==FLIGHT_LOG_PRETRIGGER)?head:0U;
  for(i=0U;i<count;i++) records[i]=pretrigger[(oldest+i)%FLIGHT_LOG_PRETRIGGER];
  head=count; triggered=1U;
}

void FlightLog_Append(const FlightLogRecord *r)
{
  if(!r||frozen) return;
  if(!triggered)
  {
    pretrigger[head]=*r; head=(uint16_t)((head+1U)%FLIGHT_LOG_PRETRIGGER);
    if(count<FLIGHT_LOG_PRETRIGGER) count++;
  }
  else if(count<FLIGHT_LOG_CAPACITY) { records[count++]=*r; head=count; }
  else FlightLog_Freeze(1U);
}

void FlightLog_Freeze(uint8_t reason) { frozen=1U; freeze_reason=reason; (void)freeze_reason; }
uint16_t FlightLog_Count(void) { return count; }
uint8_t FlightLog_IsFrozen(void) { return frozen; }
uint32_t FlightLog_QuantizationClips(void) { return quantization_clips; }
void FlightLog_NoteQuantizationClip(void) { if(quantization_clips!=0xFFFFFFFFUL) quantization_clips++; }

uint8_t FlightLog_Get(uint16_t index,FlightLogRecord *r)
{
  if(!r||index>=count) return 0U;
  if(!triggered)
  {
    uint16_t oldest=(count==FLIGHT_LOG_PRETRIGGER)?head:0U;
    *r=pretrigger[(oldest+index)%FLIGHT_LOG_PRETRIGGER];
  }
  else *r=records[index];
  return 1U;
}

static void Put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void Put32(uint8_t *p,uint32_t v)
{ p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24); }

uint8_t FlightLog_SerializeRecord(uint16_t index,uint8_t b[64])
{
  FlightLogRecord r; uint8_t i; uint16_t o=0U;
  if(!b||!FlightLog_Get(index,&r)) return 0U;
  Put32(&b[o],r.time_us);o+=4U; Put16(&b[o],r.imu_sequence_low);o+=2U;
  Put16(&b[o],r.control_dt_us);o+=2U;
  for(i=0U;i<4U;i++) { Put16(&b[o],(uint16_t)r.q_measured_q14[i]);o+=2U; }
  for(i=0U;i<4U;i++) { Put16(&b[o],(uint16_t)r.q_reference_q14[i]);o+=2U; }
  for(i=0U;i<3U;i++) { Put16(&b[o],(uint16_t)r.gyro_dps_x10[i]);o+=2U; }
  for(i=0U;i<3U;i++) { Put16(&b[o],(uint16_t)r.accel_mg[i]);o+=2U; }
  for(i=0U;i<4U;i++) { Put16(&b[o],r.applied_pulse_us[i]);o+=2U; }
  for(i=0U;i<3U;i++) { Put16(&b[o],(uint16_t)r.omega_sp_dps_x10[i]);o+=2U; }
  for(i=0U;i<3U;i++) { Put16(&b[o],(uint16_t)r.nu_request_x10[i]);o+=2U; }
  for(i=0U;i<3U;i++) { Put16(&b[o],(uint16_t)r.nu_applied_model_x10[i]);o+=2U; }
  Put16(&b[o],r.state_flags);
  return 1U;
}
