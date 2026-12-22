#ifndef FLIGHT_COMMAND_H
#define FLIGHT_COMMAND_H

/* 非阻塞地取出并处理一条由 USART2 接收层组装好的命令。 */
void FlightCommand_Poll(void);
/* 兑现之前受理的电池查询；延后执行，避免飞行窗口中的 ADC 阻塞。 */
void FlightCommand_ReportBattery(void);

#endif
