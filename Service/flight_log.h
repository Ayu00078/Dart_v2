#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include "flight_types.h"

/* 固定容量的 RAM 黑匣子；触发前保留最近样本，触发后追加直到冻结。 */
/* 主记录 224 条，触发前循环缓存 32 条，共占 16 KiB。 */
#define FLIGHT_LOG_CAPACITY 224U
#define FLIGHT_LOG_PRETRIGGER 32U
#define FLIGHT_LOG_PERIOD_MS 25U

typedef struct
{
  /* time_us 是绝对时间；其余角度/速率按字段名的倍率定点编码。 */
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
  int16_t fin_deg_x10[SERVO_COUNT];
  uint16_t applied_pulse_us[SERVO_COUNT];
  uint8_t fuzzy_kp_x100[3];
  uint8_t reserved;
} FlightLogRecord;

/* 清空本次会话和所有统计。 */
void FlightLog_Init(void);
void FlightLog_Clear(void);
/* 把触发前环形缓存按时间顺序复制到正式日志区。 */
void FlightLog_Trigger(void);
/* 追加一条记录；冻结后忽略，容量满时自动冻结。 */
void FlightLog_Append(const FlightLogRecord *record);
/* 封存当前快照，后续读取稳定；reason 目前保留在实现内部。 */
void FlightLog_Freeze(uint8_t reason);
/* 回填最近一条记录的错误码；冻结后禁止修改。 */
void FlightLog_SetLastError(uint8_t error);
uint16_t FlightLog_Count(void);
uint8_t FlightLog_IsFrozen(void);
uint8_t FlightLog_Get(uint16_t index, FlightLogRecord *record);
/* 按 DLG2 规定的显式小端字段布局序列化一条 64 字节记录。 */
uint8_t FlightLog_SerializeRecord(uint16_t index, uint8_t bytes[64]);
uint32_t FlightLog_QuantizationClips(void);
void FlightLog_NoteQuantizationClip(void);

#endif
