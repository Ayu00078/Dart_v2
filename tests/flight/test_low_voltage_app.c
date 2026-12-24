#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "tim.h"
#include "dart_app.h"
#include "flight_runtime.h"
#include "flight_command.h"
#include "console.h"
#include "telemetry.h"
#include "log_export.h"
#include "imu_task.h"
#include "buzzer.h"
#include "power.h"

/* 集成验证 DartApp_RunOnce 的低压巡检接线：BENCH 首采低→单声/PB0；FLIGHT 不采样；
 * WAIT_LAUNCH 立即重采并重新累计 6 s→四声。Flight_* 由本文件的桩提供。 */
TIM_HandleTypeDef htim4 = {0};
SPI_HandleTypeDef hspi1;
static uint32_t tick;
static int button;
static int pb0_writes;
static int pulse_active;
static uint32_t pulse_start;
typedef struct { uint32_t start, end; } Pulse;
static Pulse pulses[16];
static int pulse_count;
typedef struct { uint32_t mv; uint8_t ok; } Reading;
static Reading script[8];
static int script_len = 5;
static int script_idx;
static FlightStateCode current_state;

uint32_t HAL_GetTick(void) { return tick; }
int HAL_GPIO_ReadPin(int port, int pin) { (void)port; (void)pin; return button; }
void HAL_GPIO_WritePin(int port, int pin, int value)
{
  assert(port == GPIOB && pin == GPIO_PIN_0 && value == GPIO_PIN_SET);
  pb0_writes++;
}
void mock_compare(TIM_HandleTypeDef *t, int ch, unsigned v)
{
  assert(t == &htim4 && ch == TIM_CHANNEL_1);
  t->compare[ch] = v;
}
void HAL_Delay(uint32_t ms) { tick += ms; }
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, int ch)
{
  (void)t; (void)ch;
  return HAL_OK;
}
void Error_Handler(void) { assert(0); }
uint8_t Battery_ReadMillivolts(uint32_t *voltage_mv)
{
  Reading r;
  assert(script_idx < script_len);
  r = script[script_idx++];
  if (!r.ok) return 0U;
  *voltage_mv = r.mv;
  return 1U;
}

/* dart_app.c 依赖的最小 Flight/命令/服务桩；状态由 current_state 控制。 */
void Flight_Init(void) {}
void Flight_Run(uint32_t now) { (void)now; }
FlightStateCode Flight_State(void) { return current_state; }
PwmState Flight_PwmState(void) { return PWM_STARTED; }
void Flight_Fatal(void) {}
void Flight_StopOutput(void) {}
void FlightCommand_Poll(void) {}
void FlightCommand_ReportBattery(void) {}
void Console_Init(void) {}
void Console_Poll(uint8_t exporting) { (void)exporting; }
void Console_OnRx(void) {}
void Console_OnTx(void) {}
void Console_OnError(void) {}
uint8_t LogExport_Active(void) { return 0U; }
void LogExport_Poll(void) {}
void Telemetry_Init(void) {}
void Telemetry_Debug(uint32_t now, FlightStateCode state, uint8_t pwm_active)
{
  (void)now; (void)state; (void)pwm_active;
}
void IMU_Init(SPI_HandleTypeDef *spi) { (void)spi; }
void IMU_Task(void) {}
void IMU_OnDataReady(uint16_t gpio_pin) { (void)gpio_pin; }
void ServoControl_OnFrameStart(void) {}

static void record_at(uint32_t now)
{
  unsigned p;
  tick = now;
  DartApp_RunOnce();
  p = htim4.compare[TIM_CHANNEL_1];
  assert(p == 0U || p == 40U);
  if (p != 0U && !pulse_active)
  {
    pulse_active = 1;
    pulse_start = now;
  }
  else if (p == 0U && pulse_active)
  {
    assert(pulse_count < (int)(sizeof(pulses) / sizeof(pulses[0])));
    pulses[pulse_count].start = pulse_start;
    pulses[pulse_count].end = now;
    pulse_count++;
    pulse_active = 0;
  }
}

static uint32_t next_tick;
static void run_to(uint32_t end, FlightStateCode state)
{
  uint32_t now;
  current_state = state;
  for (now = next_tick; now <= end; ++now)
  {
    record_at(now);
  }
  next_tick = end + 1U;
}

int main(void)
{
  static const Reading low[] = {{6900, 1}, {6900, 1}, {6900, 1}, {6900, 1}, {6900, 1}};
  int i;
  memcpy(script, low, sizeof(low));
  current_state = FLIGHT_STATE_BENCH;
  tick = 0;
  DartApp_Init();
  /* Buzzer_Init 的上电双响已经结束；清掉记录，只观察低压提示。 */
  htim4.compare[TIM_CHANNEL_1] = 0U;
  pulse_active = 0;
  pulse_count = 0;
  pb0_writes = 0;
  script_idx = 0;
  next_tick = 1000U;

  /* t=1000：BENCH 立即首采 <7 V → 单声(1000..1150) + PB0 锁存。 */
  run_to(1150U, FLIGHT_STATE_BENCH);
  assert(script_idx == 1);
  assert(pb0_writes == 1);
  assert(pulse_count == 1 && pulses[0].start == 1000U && pulses[0].end == 1150U);

  /* t=1151..2999：FLIGHT 不采样，不触发新动作；PB0 保持锁存。 */
  run_to(2999U, FLIGHT_STATE_FLIGHT);
  assert(script_idx == 1 && pb0_writes == 1 && pulse_count == 1);

  /* t=3000 回到 WAIT_LAUNCH（非飞行）立即重采；随后每2 s低：
   * t=3000/5000/7000/9000 共四次 → t=9000 四声。 */
  run_to(10500U, FLIGHT_STATE_WAIT_LAUNCH);
  assert(script_idx == 5);
  assert(pb0_writes == 1);
  assert(pulse_count == 5);
  for (i = 0; i < 4; ++i)
  {
    assert(pulses[1 + i].start == 9000U + (uint32_t)i * 300U);
    assert(pulses[1 + i].end == 9150U + (uint32_t)i * 300U);
  }
  puts("low-voltage app PASS: DartApp_RunOnce gating and beep timing");
  return 0;
}
