#include "log_export.h"
#include "console.h"
#include "flight_log_csv.h"
#include "main.h"

#include <stdio.h>
#include <string.h>

static uint8_t log_export_active;
static uint32_t log_session;

static uint8_t log_csv_active;
static uint8_t log_csv_stage;
static uint8_t log_csv_pending_result;
static uint16_t log_csv_index;
static uint16_t log_csv_count;
static uint32_t log_csv_launch_us;

/* 三类发送状态任一有效时都算独占：二进制会话、CSV 流或待发送取消/错误应答。 */
uint8_t LogExport_Active(void)
{
  return log_export_active || log_csv_active || log_csv_pending_result;
}

static uint8_t ParseUnsigned(const char *text, uint8_t length, uint32_t *value)
{
  uint8_t i;
  uint32_t v = 0UL;
  if (!text || !value || length == 0U) return 0U;
  /* 手工检查十进制并在乘 10 前检查溢出，不依赖 atoi 的模糊错误语义。 */
  for (i = 0U; i < length; i++)
  {
    uint32_t digit;
    if (text[i] < '0' || text[i] > '9') return 0U;
    digit = (uint32_t)(text[i] - '0');
    if (v > (0xFFFFFFFFUL - digit) / 10UL) return 0U;
    v = v * 10UL + digit;
  }
  *value = v;
  return 1U;
}

static uint32_t Crc32Update(uint32_t crc, const uint8_t *data, uint32_t length)
{
  /* CRC-32/IEEE 逐位更新；调用方负责传入初值并在整包完成后做最终异或。 */
  uint32_t i;
  uint8_t b;
  for (i = 0U; i < length; i++)
  {
    crc ^= data[i];
    for (b = 0U; b < 8U; b++)
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0UL);
  }
  return crc;
}

/* 每轮至多发送一行；仅在 HAL 接收了数据后推进，忙时保留当前行。 */
void LogExport_Poll(void)
{
  char message[UART_TX_BUFFER_SIZE];
  uint16_t length;
  int n;
  /* UART 一次只允许一个异步发送；只有 Console_Send 接受当前行才推进阶段/索引。 */
  if (Console_Busy()) return;
  if (log_csv_pending_result)
  {
    static const uint8_t cancelled[] = "CSV_CANCELLED\r\n";
    static const uint8_t error[] = "ERR CSV_RECORD\r\n";
    const uint8_t *reply = (log_csv_pending_result == 1U) ? cancelled : error;
    uint16_t size = (log_csv_pending_result == 1U) ? (uint16_t)(sizeof(cancelled) - 1U)
                                                   : (uint16_t)(sizeof(error) - 1U);
    if (Console_Send(reply, size)) log_csv_pending_result = 0U;
    return;
  }
  if (!log_csv_active) return;
  if (log_csv_stage == 0U)
  {
    n = snprintf(message, sizeof(message), "CSV_BEGIN,%u,%lu\r\n", (unsigned int)log_csv_count,
                 (unsigned long)log_csv_launch_us);
    if (n > 0 && (uint32_t)n < sizeof(message) && Console_Send((const uint8_t *)message, (uint16_t)n))
      log_csv_stage = 1U;
  }
  else if (log_csv_stage == 1U)
  {
    static const uint8_t header[] = FLIGHT_LOG_CSV_HEADER;
    if (Console_Send(header, (uint16_t)(sizeof(header) - 1U))) log_csv_stage = 2U;
  }
  else if (log_csv_stage == 2U)
  {
    FlightLogRecord record;
    if (log_csv_index >= log_csv_count)
    {
      log_csv_stage = 3U;
      return;
    }
    if (!FlightLog_Get(log_csv_index, &record) ||
        !FlightLogCsv_FormatRow(&record, log_csv_index, log_csv_launch_us, message, sizeof(message),
                                &length))
    {
      log_csv_active = 0U;
      log_csv_pending_result = 2U;
      return;
    }
    if (Console_Send((const uint8_t *)message, length)) log_csv_index++;
  }
  else if (log_csv_stage == 3U)
  {
    n = snprintf(message, sizeof(message), "CSV_END,%u\r\n", (unsigned int)log_csv_count);
    if (n > 0 && (uint32_t)n < sizeof(message) && Console_Send((const uint8_t *)message, (uint16_t)n))
      log_csv_stage = 4U;
  }
  else
    log_csv_active = 0U;
}

/* 二进制块按绝对偏移读取，同一请求可重试，不移动隐式读指针。 */
void LogExport_Command(const char *line, uint8_t length, FlightStateCode state, uint32_t fingerprint)
{
  /* CSV 与 DLG2 互斥；清除只允许在安全状态且当前快照已冻结时进行。 */
  if (log_csv_active || log_csv_pending_result)
  {
    if (strcmp(line, "log cancel") == 0)
    {
      log_csv_active = 0U;
      log_csv_pending_result = 1U;
    }
    return;
  }
  if (log_export_active && strcmp(line, "log cancel") != 0 &&
      !(length >= 9U && memcmp(line, "log read ", 9U) == 0))
  {
    static const uint8_t e[] = "ERR EXPORT_ACTIVE\r\n";
    (void)Console_Send(e, sizeof(e) - 1U);
    return;
  }
  if (strcmp(line, "log info") == 0)
  {
    char response[96];
    int n = snprintf(response, sizeof(response), "OK LOG count:%u frozen:%u clips:%lu\r\n",
                     (unsigned int)FlightLog_Count(), (unsigned int)FlightLog_IsFrozen(),
                     (unsigned long)FlightLog_QuantizationClips());
    if (n > 0 && (uint32_t)n < sizeof(response))
      (void)Console_Send((const uint8_t *)response, (uint16_t)n);
    return;
  }
  if (strcmp(line, "log clear") == 0)
  {
    if ((state == FLIGHT_STATE_BENCH || state == FLIGHT_STATE_FINISHED) && !log_export_active &&
        FlightLog_IsFrozen())
    {
      FlightLog_Clear();
      Console_Reply(1U);
    }
    else
      Console_Reply(0U);
    return;
  }
  if (strcmp(line, "log cancel") == 0)
  {
    log_export_active = 0U;
    Console_Reply(1U);
    return;
  }
  if (strcmp(line, "log begin") == 0)
  {
    uint8_t bytes[64];
    uint16_t r;
    uint32_t crc = 0xFFFFFFFFUL;
    if (!FlightLog_IsFrozen() || FlightLog_Count() == 0U)
    {
      static const uint8_t e[] = "ERR LOG_NOT_FROZEN\r\n";
      (void)Console_Send(e, sizeof(e) - 1U);
      return;
    }
    /* 会话开始时先计算完整记录流 CRC，客户端随后按绝对偏移读取并可重试。 */
    for (r = 0U; r < FlightLog_Count(); r++)
    {
      (void)FlightLog_SerializeRecord(r, bytes);
      crc = Crc32Update(crc, bytes, 64U);
    }
    crc = crc ^ 0xFFFFFFFFUL;
    log_session = HAL_GetTick() ^ fingerprint;
    log_export_active = 1U;
    {
      char response[96];
      int n =
          snprintf(response, sizeof(response), "OK LOG %lu %lu %08lX\r\n", (unsigned long)log_session,
                   (unsigned long)FlightLog_Count() * 64UL, (unsigned long)crc);
      if (n > 0 && (uint32_t)n < sizeof(response))
        (void)Console_Send((const uint8_t *)response, (uint16_t)n);
    }
    return;
  }
  if (length >= 10U && memcmp(line, "log read ", 9U) == 0)
  {
    uint8_t split = 9U;
    uint32_t offset, requested, crc;
    uint8_t frame[152];
    uint16_t j;
    while (split < length && line[split] != ' ')
      split++;
    /* 校验会话范围、偏移、请求长度和剩余字节，防止越界序列化记录。 */
    if (!log_export_active || split == length ||
        !ParseUnsigned(&line[9], (uint8_t)(split - 9U), &offset) ||
        !ParseUnsigned(&line[split + 1U], (uint8_t)(length - split - 1U), &requested) ||
        requested == 0U || requested > 128U || offset > FlightLog_Count() * 64UL ||
        requested > FlightLog_Count() * 64UL - offset)
    {
      static const uint8_t e[] = "ERR LOG_RANGE\r\n";
      (void)Console_Send(e, sizeof(e) - 1U);
      return;
    }
    frame[0] = 'D';
    frame[1] = 'L';
    frame[2] = 'G';
    frame[3] = '2';
    frame[4] = 2U;
    frame[5] = 1U;
    frame[6] = 20U;
    frame[7] = 0U;
    for (j = 0U; j < 4U; j++)
      frame[8U + j] = (uint8_t)(log_session >> (8U * j));
    for (j = 0U; j < 4U; j++)
      frame[12U + j] = (uint8_t)(offset >> (8U * j));
    frame[16] = (uint8_t)requested;
    frame[17] = 0U;
    frame[18] = 0U;
    frame[19] = 0U;
    for (j = 0U; j < requested; j++)
    {
      uint32_t absolute = offset + j;
      uint8_t record[64];
      (void)FlightLog_SerializeRecord((uint16_t)(absolute / 64UL), record);
      frame[20U + j] = record[absolute % 64UL];
    }
    crc = Crc32Update(0xFFFFFFFFUL, frame, 20UL + requested) ^ 0xFFFFFFFFUL;
    for (j = 0U; j < 4U; j++)
      frame[20U + requested + j] = (uint8_t)(crc >> (8U * j));
    if (!Console_Send(frame, (uint16_t)(24U + requested)))
    {
      static const uint8_t e[] = "ERR BUSY\r\n";
      (void)Console_Send(e, sizeof(e) - 1U);
    }
    return;
  }
  if ((length == 1U) && (line[0] == '0'))
  {
    uint16_t r;
    FlightLogRecord record;
    if (!FlightLog_IsFrozen() || FlightLog_Count() == 0U)
    {
      static const uint8_t e[] = "ERR LOG_NOT_FROZEN\r\n";
      (void)Console_Send(e, sizeof(e) - 1U);
      return;
    }
    for (r = 0U; r < FlightLog_Count(); r++)
    {
      if (FlightLog_Get(r, &record) && (record.state_flags & 7U) == FLIGHT_STATE_LAUNCH_GUARD) break;
    }
    if (r >= FlightLog_Count())
    {
      static const uint8_t e[] = "ERR NO_FLIGHT\r\n";
      (void)Console_Send(e, sizeof(e) - 1U);
      return;
    }
    log_csv_launch_us = record.time_us;
    log_csv_count = FlightLog_Count();
    log_csv_index = 0U;
    log_csv_stage = 0U;
    log_csv_active = 1U;
    return;
  }
  Console_Reply(0U);
}
