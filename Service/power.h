#ifndef POWER_H
#define POWER_H

#include <stdint.h>

/* 按键轮询在故障循环中也必须可用，不依赖串口、IMU 或定时器。 */
/* 完成“上电先松开 → 按住 300 ms → 松开 1 s”的非阻塞关机手势后返回非零。 */
uint8_t Power_ShutdownRequested(void);
/* 按当前按键状态更新蜂鸣提示；不会等待或延时。 */
void Power_UpdateBuzzer(uint32_t now);
/* 非飞行阶段低电压巡检：立即首采、之后每 2 s 采样；单次 <7 V 单声提示并锁存 PB0 断电请求，
 * 连续 6 s 低于 7 V 再四声提示；不阻塞主循环，不改变状态/PWM/布防/命令/日志。 */
void Power_LowVoltageTask(uint32_t now, uint8_t monitor_enabled);
/* 拉高 PB0 持续请求外部电源板关机，并停留在安全循环中。 */
void Power_CutOff(void);

#endif
