#include "telemetry.h"
#include "flight_math.h"
#include "flight_log.h"
#include "imu_task.h"
#include "servo_control.h"
#include "console.h"
#include "log_export.h"
#include "openmv_task.h"
#include "gpio.h"

#include <stdio.h>
#include <string.h>

#define IMU_DEBUG_PERIOD_MS 200U

static uint32_t imu_debug_tick;
static uint8_t debug_output_enabled = 1U;
static uint32_t openmv_reported_target_count;
static OpenMV_State openmv_reported_state;
static OpenMV_Error openmv_reported_error;

void Telemetry_Init(void)
{
  imu_debug_tick = HAL_GetTick();
}

void Telemetry_Toggle(void)
{
  static const uint8_t off[] = "DEBUG OFF\r\n";
  static const uint8_t on[] = "DEBUG ON\r\n";
  const uint8_t *reply = debug_output_enabled ? off : on;
  uint16_t reply_length =
      debug_output_enabled ? (uint16_t)(sizeof(off) - 1U) : (uint16_t)(sizeof(on) - 1U);
  if (Console_Send(reply, reply_length)) debug_output_enabled = (uint8_t)!debug_output_enabled;
}

/* 日志字段按固定倍率量化；溢出时饱和，并累积裁剪次数。 */
static int16_t QuantizeLogValue(float value, float scale)
{
  float scaled = value * scale;
  if (!FlightMath_IsFinite(scaled))
  {
    FlightLog_NoteQuantizationClip();
    return 0;
  }
  if (scaled > 32767.0f)
  {
    FlightLog_NoteQuantizationClip();
    return 32767;
  }
  if (scaled < -32768.0f)
  {
    FlightLog_NoteQuantizationClip();
    return -32768;
  }
  return (int16_t)scaled;
}

void Telemetry_Record(const IMU_Sample *sample, FlightStateCode state, FlightError error,
                      const BitOpenControl *controller, uint8_t control_valid)
{
  FlightLogRecord record;
  BitOpenControlLog control_log;
  uint16_t pulse[SERVO_COUNT];
  uint8_t i;
  if (sample == 0) return;
  memset(&record, 0, sizeof(record));
  record.time_us = sample->time_us;
  record.imu_sequence_low = (uint8_t)sample->sequence;
  record.control_dt_100us = (uint8_t)((sample->dt_s * 1000000.0f) / 100.0f);
  record.state_flags = (uint8_t)(state | ((sample->flags & IMU_FLAG_VALID) ? 1U << 3 : 0U) |
                                 ((sample->flags & IMU_FLAG_GYRO_CLIPPED) ? 1U << 4 : 0U) |
                                 ((sample->flags & IMU_FLAG_ACCEL_CLIPPED) ? 1U << 5 : 0U) |
                                 ((sample->flags & IMU_FLAG_SAMPLE_GAP) ? 1U << 6 : 0U) |
                                 ((sample->flags & IMU_FLAG_CALIBRATED) ? 1U << 7 : 0U));
  record.error_code = (uint8_t)error;
  {
    float gyro[3] = {sample->gyro_rps.x, sample->gyro_rps.y, sample->gyro_rps.z};
    float accel[3] = {sample->accel_mps2.x, sample->accel_mps2.y, sample->accel_mps2.z};
    for (i = 0U; i < 3U; i++)
    {
      record.gyro_dps_x10[i] = QuantizeLogValue(gyro[i], 572.9578f);
      record.accel_mg[i] = QuantizeLogValue(accel[i], 101.9716f);
    }
  }
  BitOpenControl_GetLogData(controller, &control_log);
  for (i = 0U; i < 3U; i++)
  {
    record.face_measured_deg_x10[i] = QuantizeLogValue(control_log.measured_deg[i], 10.0f);
    record.face_target_deg_x10[i] = QuantizeLogValue(control_log.target_deg[i], 10.0f);
    record.control_error_x10[i] = QuantizeLogValue(control_log.error_deg[i], 10.0f);
    record.control_output_x10[i] = QuantizeLogValue(control_valid ? control_log.output[i] : 0.0f, 10.0f);
    if (control_log.kp[i] > 2.55f)
      record.fuzzy_kp_x100[i] = 255U;
    else if (control_log.kp[i] > 0.0f)
      record.fuzzy_kp_x100[i] = (uint8_t)(control_log.kp[i] * 100.0f + 0.5f);
  }
  ServoControl_GetApplied(pulse, 0, 0);
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    record.fin_deg_x10[i] =
        QuantizeLogValue(state == FLIGHT_STATE_FLIGHT ? controller->fin_deg[i] : 0.0f, 10.0f);
    record.applied_pulse_us[i] = pulse[i];
  }
  record.reserved = (uint8_t)controller->phase;
  FlightLog_Append(&record);
}

void Telemetry_Debug(uint32_t now, FlightStateCode state, uint8_t pwm_active)
{
  const IMU_Status *status;
  char message[UART_TX_BUFFER_SIZE];
  int length;
  int32_t roll;
  int32_t pitch;
  int32_t yaw;

  if (!debug_output_enabled || LogExport_Active() ||
      (uint32_t)(now - imu_debug_tick) < IMU_DEBUG_PERIOD_MS)
  {
    return;
  }
  imu_debug_tick = now;
  status = IMU_GetStatus();
  roll = (int32_t)(status->roll_deg * 10.0f);
  pitch = (int32_t)(status->pitch_deg * 10.0f);
  yaw = (int32_t)(status->yaw_deg * 10.0f);
  /* R/P/Y 为兼容既有解析器仍按十分之一度输出；X/Y/Z 是相同的欧拉角，
   * 按度格式化为十进制文本。
   */
  length = snprintf(
      message, sizeof(message),
      "ms:%lu F:%u I:%u e:%u R:%ld P:%ld Y:%ld Xdeg:%s%ld.%01ld Ydeg:%s%ld.%01ld Zdeg:%s%ld.%01ld A:%lu "
      "G:%lu C:%u T:%lu V:%u B:%u S:%u U:%lu O:%lu E:%lu key%d\r\n",
      (unsigned long)now, (unsigned int)state, (unsigned int)status->state, (unsigned int)status->error,
      (long)roll, (long)pitch, (long)yaw, (roll < 0) ? "-" : "", (long)((roll < 0) ? -roll : roll) / 10L,
      (long)((roll < 0) ? -roll : roll) % 10L, (pitch < 0) ? "-" : "",
      (long)((pitch < 0) ? -pitch : pitch) / 10L, (long)((pitch < 0) ? -pitch : pitch) % 10L,
      (yaw < 0) ? "-" : "", (long)((yaw < 0) ? -yaw : yaw) / 10L, (long)((yaw < 0) ? -yaw : yaw) % 10L,
      (unsigned long)(status->accel_norm_mps2 * 100.0f), (unsigned long)(status->gyro_norm_rps * 100.0f),
      /* C/T/V/B 是历史保留字段，固定为零，维持调试行格式。 */
      0U, 0UL, 0U, 0U, (unsigned int)pwm_active, (unsigned long)status->attitude_update_count,
      (unsigned long)status->gyro_overrun_count, (unsigned long)status->spi_error_count,
      HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1));
  if ((length > 0) && ((uint32_t)length < sizeof(message)))
  {
    (void)Console_Send((const uint8_t *)message, (uint16_t)length);
  }
}

void Telemetry_OpenMV(void)
{
  const OpenMV_Status *status = OpenMV_GetStatus();
  char message[UART_TX_BUFFER_SIZE];
  int length = 0;

  if (!debug_output_enabled || LogExport_Active()) return;
  if (status->target_count != openmv_reported_target_count)
  {
    length = snprintf(message, sizeof(message), "OpenMV x:%u y:%u w:%u h:%u cx:%u cy:%u\r\n",
                      (unsigned int)status->target.x, (unsigned int)status->target.y,
                      (unsigned int)status->target.width, (unsigned int)status->target.height,
                      (unsigned int)status->target.center_x, (unsigned int)status->target.center_y);
    if ((length > 0) && (Console_Send((const uint8_t *)message, (uint16_t)length) != 0U))
    {
      openmv_reported_target_count = status->target_count;
    }
  }
  else if ((status->state == OPENMV_STATE_ERROR) &&
           ((status->state != openmv_reported_state) || (status->error != openmv_reported_error)))
  {
    length = snprintf(message, sizeof(message), "OpenMV error:%u\r\n", (unsigned int)status->error);
    if ((length > 0) && (Console_Send((const uint8_t *)message, (uint16_t)length) != 0U))
    {
      openmv_reported_state = status->state;
      openmv_reported_error = status->error;
    }
  }
}
