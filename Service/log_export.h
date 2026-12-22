#ifndef LOG_EXPORT_H
#define LOG_EXPORT_H

#include "flight_types.h"

/* CSV 或 DLG2 正在占用 USART2 时返回非零，应用据此避免插入其他文本。 */
/* 导出会话独占串口，非日志命令由应用层处理。 */
uint8_t LogExport_Active(void);
/* 每次最多启动/推进一帧异步输出，不能在主循环中等待串口发送完成。 */
void LogExport_Poll(void);
/* 解析 info/clear/cancel/CSV/DLG2 命令，并检查当前飞行状态和配置指纹。 */
void LogExport_Command(const char *line, uint8_t length, FlightStateCode state, uint32_t fingerprint);

#endif
