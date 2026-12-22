#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>

#define CONSOLE_LINE_SIZE 98U
#define UART_TX_BUFFER_SIZE 512U

/* USART2 行式控制台：IRQ 只搬运字节，命令由主循环读取并解析。 */
void Console_Init(void);
/* 取走当前唯一一条完整 CRLF 命令；没有命令时返回 0。输出会附加字符串结束符。 */
uint8_t Console_ReadLine(char line[CONSOLE_LINE_SIZE]);
/* 启动一次异步发送；发送完成前 TX 缓冲区被占用，忙或参数无效时返回 0。 */
uint8_t Console_Send(const uint8_t *data, uint16_t length);
/* 发送统一的 ok/error 文本回复。 */
void Console_Reply(uint8_t ok);
/* 查询 USART2 当前是否正在异步发送。 */
uint8_t Console_Busy(void);
/* 主循环补做 RX 重启和错误提示；导出期间暂缓提示以免破坏数据流。 */
void Console_Poll(uint8_t exporting);
/* 以下三个入口只由对应 HAL 中断回调调用。 */
void Console_OnRx(void);
void Console_OnTx(void);
void Console_OnError(void);

#endif
