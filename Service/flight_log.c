#include "flight_log.h"
#include <string.h>

typedef char FlightLogRecordMustBe64Bytes[(sizeof(FlightLogRecord) == 64U) ? 1 : -1];
typedef char FlightLogStorageWithinBudget[(((FLIGHT_LOG_CAPACITY + FLIGHT_LOG_PRETRIGGER) *
                                            sizeof(FlightLogRecord)) <= 16U * 1024U)
                                              ? 1
                                              : -1];

static FlightLogRecord records[FLIGHT_LOG_CAPACITY];
static FlightLogRecord pretrigger[FLIGHT_LOG_PRETRIGGER];
static uint16_t count;
static uint16_t head;
static uint8_t triggered;
static uint8_t frozen;
static uint8_t freeze_reason;
static uint32_t quantization_clips;

/* 触发前用小环形区覆盖旧记录；触发后用线性区保存完整发射及结束尾段。 */
/* 日志先写入触发前环形缓存；触发后转为线性记录，冻结后只读。 */

void FlightLog_Init(void)
{
  FlightLog_Clear();
}

void FlightLog_Clear(void)
{
  count = 0U;
  head = 0U;
  triggered = 0U;
  frozen = 0U;
  freeze_reason = 0U;
  quantization_clips = 0UL;
}

void FlightLog_Trigger(void)
{
  uint16_t i, oldest;
  if (triggered || frozen) return;
  /* 环满时 head 指向最旧项；未满时有效数据从 0 开始。 */
  oldest = (count == FLIGHT_LOG_PRETRIGGER) ? head : 0U;
  for (i = 0U; i < count; i++)
    records[i] = pretrigger[(oldest + i) % FLIGHT_LOG_PRETRIGGER];
  head = count;
  triggered = 1U;
}

void FlightLog_Append(const FlightLogRecord *r)
{
  if (!r || frozen) return;
  /* 两种缓存模式使用不同索引规则：触发前循环覆盖，触发后只向尾部追加。 */
  if (!triggered)
  {
    pretrigger[head] = *r;
    head = (uint16_t)((head + 1U) % FLIGHT_LOG_PRETRIGGER);
    if (count < FLIGHT_LOG_PRETRIGGER) count++;
  }
  else if (count < FLIGHT_LOG_CAPACITY)
  {
    records[count++] = *r;
    head = count;
  }
  else
    FlightLog_Freeze(1U);
}

void FlightLog_Freeze(uint8_t reason)
{
  frozen = 1U;
  freeze_reason = reason;
  (void)freeze_reason;
}
void FlightLog_SetLastError(uint8_t error)
{
  /* 冻结后的记录是本次会话的最终证据。即使调用方已检查冻结状态，
   * 这里仍再次拦截，避免传输、导出或故障恢复流程改写可读取的记录。 */
  if (frozen) return;
  if (count == 0U) return;
  if (triggered)
    records[count - 1U].error_code = error;
  else
  {
    uint16_t index = (uint16_t)((head + FLIGHT_LOG_PRETRIGGER - 1U) % FLIGHT_LOG_PRETRIGGER);
    pretrigger[index].error_code = error;
  }
}
uint16_t FlightLog_Count(void)
{
  return count;
}
uint8_t FlightLog_IsFrozen(void)
{
  return frozen;
}
uint32_t FlightLog_QuantizationClips(void)
{
  return quantization_clips;
}
void FlightLog_NoteQuantizationClip(void)
{
  if (frozen) return;
  if (quantization_clips != 0xFFFFFFFFUL) quantization_clips++;
}

uint8_t FlightLog_Get(uint16_t index, FlightLogRecord *r)
{
  if (!r || index >= count) return 0U;
  /* 触发前需把逻辑顺序映射回环形物理位置，触发后索引就是线性数组下标。 */
  if (!triggered)
  {
    uint16_t oldest = (count == FLIGHT_LOG_PRETRIGGER) ? head : 0U;
    *r = pretrigger[(oldest + index) % FLIGHT_LOG_PRETRIGGER];
  }
  else
    *r = records[index];
  return 1U;
}

static void Put16(uint8_t *p, uint16_t v)
{
  /* 显式拆字节以固定协议小端序，不依赖 MCU 内存布局或结构体填充。 */
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void Put32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

uint8_t FlightLog_SerializeRecord(uint16_t index, uint8_t b[64])
{
  FlightLogRecord r;
  uint8_t i;
  uint16_t o = 0U;
  if (!b || !FlightLog_Get(index, &r)) return 0U;
  Put32(&b[o], r.time_us);
  o += 4U;
  b[o++] = r.imu_sequence_low;
  b[o++] = r.control_dt_100us;
  b[o++] = r.state_flags;
  b[o++] = r.error_code;
  for (i = 0U; i < 3U; i++)
  {
    Put16(&b[o], (uint16_t)r.face_measured_deg_x10[i]);
    o += 2U;
  }
  for (i = 0U; i < 3U; i++)
  {
    Put16(&b[o], (uint16_t)r.face_target_deg_x10[i]);
    o += 2U;
  }
  for (i = 0U; i < 3U; i++)
  {
    Put16(&b[o], (uint16_t)r.control_error_x10[i]);
    o += 2U;
  }
  for (i = 0U; i < 3U; i++)
  {
    Put16(&b[o], (uint16_t)r.control_output_x10[i]);
    o += 2U;
  }
  for (i = 0U; i < 3U; i++)
  {
    Put16(&b[o], (uint16_t)r.gyro_dps_x10[i]);
    o += 2U;
  }
  for (i = 0U; i < 3U; i++)
  {
    Put16(&b[o], (uint16_t)r.accel_mg[i]);
    o += 2U;
  }
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    Put16(&b[o], (uint16_t)r.fin_deg_x10[i]);
    o += 2U;
  }
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    Put16(&b[o], r.applied_pulse_us[i]);
    o += 2U;
  }
  for (i = 0U; i < 3U; i++)
    b[o++] = r.fuzzy_kp_x100[i];
  b[o++] = r.reserved;
  if (o != 64U) return 0U;
  return 1U;
}
