#include "flight_command.h"
#include "flight_runtime.h"
#include "console.h"
#include "battery.h"
#include "log_export.h"
#include "telemetry.h"
#include "servo_limits.h"
#include "main.h"

#include <stdio.h>
#include <string.h>

static uint8_t battery_report_pending;

/* 发射保护期和飞行期禁止执行可能占用主循环的电池 ADC 查询。 */
static uint8_t BatteryBlocked(void)
{
  return Flight_State() == FLIGHT_STATE_LAUNCH_GUARD || Flight_State() == FLIGHT_STATE_FLIGHT;
}

void FlightCommand_ReportBattery(void)
{
  char message[48];
  uint32_t voltage_mv;
  int length;
  /* 受理后延迟兑现；重新检查状态以处理请求刚受理便进入飞行的情况。 */
  if (!battery_report_pending) return;
  /* 受理请求后状态可能变化，必须在轮询 ADC 前再检查一次。 */
  if (BatteryBlocked())
  {
    battery_report_pending = 0U;
    Console_Reply(0U);
    return;
  }
  if (Console_Busy() || LogExport_Active()) return;
  if (Battery_ReadMillivolts(&voltage_mv) != 0U)
  {
    length = snprintf(message, sizeof(message), "Battery:%lu.%02luV\r\n",
                      (unsigned long)(voltage_mv / 1000U), (unsigned long)((voltage_mv % 1000U) / 10U));
  }
  else
    length = snprintf(message, sizeof(message), "Battery ADC error\r\n");
  if ((length > 0) && ((uint32_t)length < sizeof(message)) &&
      (Console_Send((const uint8_t *)message, (uint16_t)length) != 0U))
    battery_report_pending = 0U;
}

/* 只接受位置缩写、一个空格和四位十进制微秒值，拒绝旧数字通道和多余字符。 */
static uint8_t BenchCommand(const char *line, uint8_t length)
{
  ServoPosition position;
  uint16_t pulse = 0U;
  uint8_t i;
  /* 固定格式避免宽松解析把错误输入意外解释成执行器命令。 */
  if (length != 7U || line[2] != ' ') return 0U;
  if (memcmp(line, "LU", 2U) == 0)
    position = SERVO_LEFT_UP;
  else if (memcmp(line, "RU", 2U) == 0)
    position = SERVO_RIGHT_UP;
  else if (memcmp(line, "LD", 2U) == 0)
    position = SERVO_LEFT_DOWN;
  else if (memcmp(line, "RD", 2U) == 0)
    position = SERVO_RIGHT_DOWN;
  else
    return 0U;
  for (i = 3U; i < length; i++)
  {
    if (line[i] < '0' || line[i] > '9') return 0U;
    pulse = (uint16_t)(pulse * 10U + (line[i] - '0'));
  }
  return Flight_BenchPulse(position, pulse);
}

void FlightCommand_Poll(void)
{
  char line[CONSOLE_LINE_SIZE];
  uint8_t length = Console_ReadLine(line);
  if (!length) return;
  /* 导出期间串口由日志服务独占；其余命令才进入状态、布防或台架分支。 */
  if (LogExport_Active() || strcmp(line, "0") == 0 || strncmp(line, "log ", 4U) == 0)
  {
    uint32_t fingerprint = strcmp(line, "log begin") == 0 ? Flight_Fingerprint() : 0U;
    LogExport_Command(line, length, Flight_State(), fingerprint);
    return;
  }
  if (strcmp(line, "status") == 0)
  {
    char response[96];
    static const char *const stop_result[] = {"NA", "PENDING", "OK", "FAILED"};
    int n = snprintf(response, sizeof(response), "state:%u error:%u config:%s stop:%s\r\n",
                     (unsigned int)Flight_State(), (unsigned int)Flight_Error(),
                     Flight_ConfigValid() ? "CALIBRATED" : "CONFIG_UNCALIBRATED",
                     stop_result[Flight_PwmState()]);
    if (n > 0 && (uint32_t)n < sizeof(response))
      (void)Console_Send((const uint8_t *)response, (uint16_t)n);
    return;
  }
  if (strcmp(line, "1") == 0)
    Telemetry_Toggle();
  else if (strcmp(line, "disarm") == 0)
    Console_Reply(Flight_Disarm());
  else if (strcmp(line, "5") == 0)
    Console_Reply(Flight_Arm(HAL_GetTick()));
  else if (strcmp(line, "battery") == 0)
  {
    if (BatteryBlocked())
      Console_Reply(0U);
    else
      battery_report_pending = 1U;
  }
  else
    Console_Reply(BenchCommand(line, length));
}
