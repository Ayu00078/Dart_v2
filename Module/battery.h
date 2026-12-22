#ifndef BATTERY_H
#define BATTERY_H

#include <stdint.h>

/* 读取电池端电压（mV）。轮询 ADC，只能从允许阻塞的主循环调用。 */
/* 失败返回 0；成功时通过输出参数返回换算后的毫伏值。 */
uint8_t Battery_ReadMillivolts(uint32_t *voltage_mv);

#endif
