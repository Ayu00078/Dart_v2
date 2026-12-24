#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "tim.h"
#include "buzzer.h"
#include "power.h"

/* 用生产的 Service/power.c 与 Module/buzzer.c 验证低电压巡检契约。每个 argv[1] 模式
 * 在独立进程中运行，天然获得干净的静态状态。Battery_ReadMillivolts 用脚本替身。 */
TIM_HandleTypeDef htim4 = {0};
static uint32_t tick;
static int button;
static int pb0_writes;
static int pulse_active;
static uint32_t pulse_start;
typedef struct { uint32_t start, end; } Pulse;
static Pulse pulses[16];
static int pulse_count;
static int script_idx;
typedef struct { uint32_t mv; uint8_t ok; } Reading;
static Reading script[16];
static int script_len;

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
void HAL_Delay(uint32_t ms) { (void)ms; }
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

static void set_script(const Reading *r, int n)
{
  assert(n > 0 && n <= (int)(sizeof(script) / sizeof(script[0])));
  memcpy(script, r, n * sizeof(Reading));
  script_len = n;
  script_idx = 0;
}

static void record_at(uint32_t now)
{
  unsigned p;
  tick = now;
  Power_UpdateBuzzer(now);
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
static void run_to(uint32_t end, uint8_t allowed)
{
  uint32_t now;
  for (now = next_tick; now <= end; ++now)
  {
    tick = now;
    Power_LowVoltageTask(now, allowed);
    record_at(now);
  }
  next_tick = end + 1U;
}

static void expect_pulse(int idx, uint32_t start, uint32_t end)
{
  assert(idx < pulse_count);
  assert(pulses[idx].start == start && pulses[idx].end == end);
}

static void expect_single_at(uint32_t start)
{
  assert(pulse_count >= 1);
  expect_pulse(0, start, start + 150U);
  assert(pb0_writes == 1);
}

static void expect_four_after(uint32_t start_idx, uint32_t first)
{
  int i;
  assert(pulse_count == (int)start_idx + 4);
  for (i = 0; i < 4; ++i)
  {
    expect_pulse((int)start_idx + i, first + (uint32_t)i * 300U,
                 first + (uint32_t)i * 300U + 150U);
  }
}

int main(int argc, char **argv)
{
  static const Reading all_high[] = {{7500, 1}, {7500, 1}, {7500, 1}, {7500, 1}};
  static const Reading single_script[] = {{7000, 1}, {6999, 1}, {7500, 1}};
  static const Reading four_script[] = {{6900, 1}, {6900, 1}, {6900, 1}, {6900, 1},
                                        {6900, 1}, {6900, 1}, {6900, 1}};
  static const Reading interrupted_script[] = {{6900, 1}, {7500, 1}, {6900, 1},
                                                {6900, 1}, {6900, 1}, {6900, 1}};
  static const Reading fail_script[] = {{6900, 1}, {0, 0}, {6900, 1},
                                        {6900, 1}, {6900, 1}, {6900, 1}};
  static const Reading fail_first_script[] = {{0, 0}, {6900, 1}, {6900, 1},
                                              {6900, 1}, {6900, 1}};
  static const Reading restart_script[] = {{6900, 1}, {6900, 1}, {6900, 1}, {6900, 1}, {6900, 1}};
  static const Reading arm_priority_script[] = {{6900, 1}};
  const char *mode;
  assert(argc == 2);
  mode = argv[1];

  if (strcmp(mode, "high") == 0)
  {
    set_script(all_high, 4);
    run_to(6000U, 1U);
    assert(script_idx == 4 && pb0_writes == 0 && pulse_count == 0);
  }
  else if (strcmp(mode, "single") == 0)
  {
    /* 7000 mV 不算低（严格 <7000），6999 mV 才触发单声+PB0，之后回升不释放 PB0。 */
    set_script(single_script, 3);
    run_to(5000U, 1U);
    assert(script_idx == 3);
    expect_single_at(2000U);
    assert(pulse_count == 1);
  }
  else if (strcmp(mode, "four") == 0)
  {
    /* t=0/2/4/6 s 均低 → t=6 s 四声；持续低到 t=12 s 也不重复。 */
    set_script(four_script, 7);
    run_to(12500U, 1U);
    assert(script_idx == 7);
    expect_single_at(0U);
    expect_four_after(1U, 6000U);
  }
  else if (strcmp(mode, "interrupted") == 0)
  {
    /* t=2 s 回升打断；t=4/6/8/10 s 重新连续四次低（跨度6 s）→ t=10 s 四声。 */
    set_script(interrupted_script, 6);
    run_to(11500U, 1U);
    assert(script_idx == 6);
    expect_single_at(0U);
    expect_four_after(1U, 10000U);
  }
  else if (strcmp(mode, "read_fail") == 0)
  {
    /* ADC 失败不算低且打断连续计时；之后从 t=4 s 重新累计 6 s → t=10 s 四声。 */
    set_script(fail_script, 6);
    run_to(11500U, 1U);
    assert(script_idx == 6);
    expect_single_at(0U);
    expect_four_after(1U, 10000U);
  }
  else if (strcmp(mode, "fail_first") == 0)
  {
    /* 首次读取失败不动作；t=2 s 首次低才单声；t=2/4/6/8 s 连续低 → t=8 s 四声。 */
    set_script(fail_first_script, 5);
    run_to(9500U, 1U);
    assert(script_idx == 5);
    expect_single_at(2000U);
    expect_four_after(1U, 8000U);
  }
  else if (strcmp(mode, "state_restart") == 0)
  {
    /* t=0 首次低单声；t=2..6 s 进入飞行停止采样并清除连续低；t=6 s 回到监控立即首采，
     * 重新按 t=6/8/10/12 s 连续低 → t=12 s 四声（不是 t=6 s）。 */
    set_script(restart_script, 5);
    run_to(1999U, 1U);
    assert(script_idx == 1 && pulse_count == 1 && pb0_writes == 1);
    run_to(5999U, 0U);
    assert(script_idx == 1 && pulse_count == 1);
    run_to(13500U, 1U);
    assert(script_idx == 5);
    expect_single_at(0U);
    expect_four_after(1U, 12000U);
  }
  else if (strcmp(mode, "excluded") == 0)
  {
    /* 全程处于 LAUNCH_GUARD/FLIGHT：不采样、不蜂鸣、不写 PB0。 */
    script_len = 0;
    script_idx = 0;
    run_to(10000U, 0U);
    assert(script_idx == 0 && pb0_writes == 0 && pulse_count == 0);
  }
  else if (strcmp(mode, "arm_priority") == 0)
  {
    /* 布防双响进行中发生首次低电压：低电压取消布防双响并只发单声，之后不再补布防声。 */
    set_script(arm_priority_script, 1);
    Buzzer_Arm(0U);
    run_to(500U, 1U);
    assert(script_idx == 1);
    expect_single_at(0U);
    assert(pulse_count == 1);
  }
  else
  {
    assert(0);
  }

  printf("low-voltage PASS: %s\n", mode);
  return 0;
}
