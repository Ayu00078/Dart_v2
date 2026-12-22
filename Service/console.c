#include "console.h"
#include "usart.h"

#include <string.h>

/* 中断逐字节接收，主循环只取完整的 CRLF 行。当前最多挂起一条命令。 */
static char rx_line[CONSOLE_LINE_SIZE];
static char command_buffer[CONSOLE_LINE_SIZE];
static uint8_t rx_byte;
static uint8_t rx_count;
static volatile uint8_t command_ready;
static volatile uint8_t rx_discard;
static volatile uint8_t rx_retry, rx_error_pending;
static volatile uint32_t rx_retry_tick;
static uint8_t uart_tx_buffer[UART_TX_BUFFER_SIZE];
static volatile uint8_t tx_busy_flag;
static volatile uint8_t uart_overflow_pending;

/* 安装 USART2 单字节中断接收；之后每个完成回调都会重新挂接下一字节。 */
void Console_Init(void)
{
  if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1) != HAL_OK)
  {
    Error_Handler();
  }
}

uint8_t Console_ReadLine(char line[CONSOLE_LINE_SIZE])
{
  uint8_t length;
  if (!command_ready) return 0U;
  /* 在短临界区中复制并清标志，避免主循环与 RX 中断同时修改命令缓冲区。 */
  {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    length = command_ready;
    memcpy(line, command_buffer, length);
    command_ready = 0U;
    __set_PRIMASK(primask);
  }
  line[length] = '\0';
  return length;
}

uint8_t Console_Busy(void)
{
  return tx_busy_flag;
}

void Console_Reply(uint8_t ok)
{
  static const uint8_t uart_reply[] = "ok\r\n";
  static const uint8_t uart_error[] = "error\r\n";
  (void)Console_Send(ok ? uart_reply : uart_error,
                     ok ? sizeof(uart_reply) - 1U : sizeof(uart_error) - 1U);
}

/* HAL 异步发送期间独占缓冲区，完成中断才释放；忙时由调用者决定是否重试。 */
uint8_t Console_Send(const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef result;
  uint32_t primask;

  if ((data == NULL) || (length == 0U) || (length > UART_TX_BUFFER_SIZE))
  {
    return 0U;
  }

  /* 先复制到静态缓冲区，再启动 HAL；调用者传入的临时栈内存可立即复用。 */
  primask = __get_PRIMASK();
  __disable_irq();
  if (tx_busy_flag != 0U)
  {
    __set_PRIMASK(primask);

    return 0U;
  }
  memcpy(uart_tx_buffer, data, length);
  tx_busy_flag = 1U;
  result = HAL_UART_Transmit_IT(&huart2, uart_tx_buffer, length);
  if (result != HAL_OK)
  {
    tx_busy_flag = 0U;
  }
  __set_PRIMASK(primask);
  return (result == HAL_OK) ? 1U : 0U;
}

static void DiscardRxLine(void)
{
  /* 错误或过长行从此处开始丢弃，直到识别到完整 CRLF 才恢复解析。 */
  rx_count = 0U;
  rx_discard = 1U;
  rx_error_pending = 1U;
}

/* 在接收中断或临界区内调用。HAL 可能仍在等待上次挂起的单字节接收。 */
static void ResumeRx(void)
{
  /* HAL 错误回调时旧接收可能尚未退出 BUSY；延后重试，不在中断里死循环。 */
  if (huart2.RxState == HAL_UART_STATE_BUSY_RX || HAL_UART_Receive_IT(&huart2, &rx_byte, 1U) == HAL_OK)
    rx_retry = 0U;
  else
  {
    DiscardRxLine();
    rx_retry_tick = HAL_GetTick();
    rx_retry = 1U;
  }
}

void Console_OnError(void)
{
  DiscardRxLine();
  ResumeRx();
}
void Console_OnTx(void)
{
  tx_busy_flag = 0U;
}

void Console_OnRx(void)
{
  /* 错误回调可能晚于 RXNE 到达，损坏的行必须一直丢弃到下个 CRLF。 */
  /* 接收状态机：逐字节累积 → CRLF 封口 → 发布一条命令；忙时丢弃新行并报溢出。 */
  if (huart2.ErrorCode != HAL_UART_ERROR_NONE)
  {
    DiscardRxLine();
    return;
  }
  if (rx_discard != 0U)
  {
    if ((rx_count != 0U) && (rx_line[0] == '\r') && (rx_byte == '\n'))
    {
      rx_discard = 0U;
      rx_count = 0U;
    }
    else
    {
      rx_line[0] = (char)rx_byte;
      rx_count = 1U;
    }
  }
  else
  {
    if (rx_byte == 0U || rx_count >= (CONSOLE_LINE_SIZE - 1U))
    {
      rx_discard = (uint8_t)!(rx_count && rx_line[rx_count - 1U] == '\r' && rx_byte == '\n');
      rx_line[0] = (char)rx_byte;
      rx_count = rx_discard;
      uart_overflow_pending = 1U;
    }
    else
    {
      rx_line[rx_count++] = (char)rx_byte;
      if ((rx_count >= 2U) && (rx_line[rx_count - 2U] == '\r') && (rx_line[rx_count - 1U] == '\n'))
      {
        if (command_ready == 0U)
        {
          memcpy(command_buffer, rx_line, rx_count - 2U);
          command_ready = rx_count - 2U;
          if (command_ready == 0U) uart_overflow_pending = 1U;
        }
        else
          uart_overflow_pending = 1U;
        rx_count = 0U;
      }
    }
  }

  ResumeRx();
}

void Console_Poll(uint8_t exporting)
{
  static const uint8_t message[] = "ERR UART_RX\r\n";
  uint32_t mask;
  /* 中断中只设置标志；定时重试和文本诊断放在主循环，避免 ISR 做复杂工作。 */
  if (rx_retry || rx_error_pending)
  {
    mask = __get_PRIMASK();
    __disable_irq();
    if (rx_retry && (uint32_t)(HAL_GetTick() - rx_retry_tick) >= 10U) ResumeRx();
    if (rx_error_pending && !exporting && Console_Send(message, sizeof(message) - 1U))
      rx_error_pending = 0U;
    __set_PRIMASK(mask);
  }
  if (uart_overflow_pending && !exporting)
  {
    static const uint8_t overflow_message[] = "UART RX overflow\r\n";
    if (Console_Send(overflow_message, sizeof(overflow_message) - 1U)) uart_overflow_pending = 0U;
  }
}
