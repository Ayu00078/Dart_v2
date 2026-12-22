#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

typedef enum
{
  /* 普通模式允许布防双响；另外两种由电源按键状态覆盖。 */
  BUZZER_NORMAL,
  BUZZER_RELEASE,
  BUZZER_SHUTDOWN
} BuzzerMode;
/* 启动 TIM4 蜂鸣器并完成阻塞式上电双响。 */
void Buzzer_Init(void);
/* 安排一次非阻塞布防提示，从给定毫秒时刻开始计时。 */
void Buzzer_Arm(uint32_t now);
void Buzzer_CancelArm(void);
void Buzzer_Update(uint32_t now, BuzzerMode mode, uint32_t elapsed_ms);
/* 立即将蜂鸣 PWM 比较值写为 0。 */
void Buzzer_Silence(void);

#endif
