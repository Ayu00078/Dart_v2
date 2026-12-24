#include "power.h"
#include "battery.h"
#include "buzzer.h"
#include "gpio.h"

typedef enum
{
  /* 状态机要求上电时按键先释放，防止按住上电被误当作关机请求。 */
  POWER_WAIT_START_RELEASE,
  POWER_WAIT_PRESS,
  POWER_TIMING_HOLD,
  POWER_WAIT_RELEASE,
  POWER_TIMING_RELEASE
} PowerButtonState;

#define POWER_OFF_HOLD_MS 300U
#define POWER_OFF_RELEASE_MS 1000U
#define POWER_LOW_BATTERY_MV 7000U
#define POWER_LOW_SAMPLE_MS 2000U
#define POWER_LOW_CONFIRM_MS 6000U
#define POWER_LOW_CONFIRM_SAMPLES 4U

static PowerButtonState power_button_state;
static uint32_t power_button_tick;
static uint32_t power_beep_tick;
static uint8_t low_voltage_cutoff_latched;
static uint8_t low_voltage_four_beep_done;
static uint8_t low_voltage_streak_active;
static uint8_t low_voltage_streak_count;
static uint32_t low_voltage_streak_start_tick;
static uint8_t low_voltage_monitor_active;
static uint8_t low_voltage_schedule_valid;
static uint32_t low_voltage_next_sample_tick;

/* 上电先等松键；按住达标后需持续松开，避免误关机。 */
uint8_t Power_ShutdownRequested(void)
{
  GPIO_PinState button = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
  uint32_t now = HAL_GetTick();

  /* 用时间差而非延时实现消抖/长按，主循环在计时期间仍可照常服务飞控。 */
  switch (power_button_state)
  {
  case POWER_WAIT_START_RELEASE:
    if (button == GPIO_PIN_RESET)
    {
      power_button_state = POWER_WAIT_PRESS;
    }
    break;

  case POWER_WAIT_PRESS:
    if (button == GPIO_PIN_SET)
    {
      power_button_tick = now;
      power_button_state = POWER_TIMING_HOLD;
    }
    break;

  case POWER_TIMING_HOLD:
    if (button == GPIO_PIN_RESET)
    {
      power_button_state = POWER_WAIT_PRESS;
    }
    else if ((uint32_t)(now - power_button_tick) >= POWER_OFF_HOLD_MS)
    {
      power_beep_tick = now;
      power_button_state = POWER_WAIT_RELEASE;
    }
    break;

  case POWER_WAIT_RELEASE:
    if (button == GPIO_PIN_RESET)
    {
      power_button_tick = now;
      power_button_state = POWER_TIMING_RELEASE;
    }
    break;

  case POWER_TIMING_RELEASE:
    if (button == GPIO_PIN_SET)
    {
      power_button_state = POWER_WAIT_RELEASE;
    }
    else if ((uint32_t)(now - power_button_tick) >= POWER_OFF_RELEASE_MS)
    {
      return 1U;
    }
    break;

  default:
    power_button_state = POWER_WAIT_START_RELEASE;
    break;
  }
  return 0U;
}

void Power_UpdateBuzzer(uint32_t now)
{
  if (power_button_state == POWER_WAIT_RELEASE)
    Buzzer_Update(now, BUZZER_RELEASE, now - power_beep_tick);
  else if (power_button_state == POWER_TIMING_RELEASE)
    Buzzer_Update(now, BUZZER_SHUTDOWN, now - power_button_tick);
  else
    Buzzer_Update(now, BUZZER_NORMAL, 0U);
}

static void RequestPowerCutoff(void)
{
  /* PB0 为保持型高有效断电请求；不静音、不死循环，调用方可继续调试。 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
}

void Power_LowVoltageTask(uint32_t now, uint8_t monitor_enabled)
{
  uint32_t voltage_mv;

  if (monitor_enabled == 0U)
  {
    /* 进入 LAUNCH_GUARD/FLIGHT 时停止采样；回到监控状态后立即重新首采并重算连续低。 */
    low_voltage_monitor_active = 0U;
    low_voltage_schedule_valid = 0U;
    low_voltage_streak_active = 0U;
    low_voltage_streak_count = 0U;
    return;
  }

  if (low_voltage_monitor_active == 0U)
  {
    /* 重新进入监控：立即采样，连续低计时从这次采样重新开始。 */
    low_voltage_monitor_active = 1U;
    low_voltage_schedule_valid = 0U;
    low_voltage_streak_active = 0U;
    low_voltage_streak_count = 0U;
  }
  if (low_voltage_schedule_valid != 0U &&
      (uint32_t)(now - low_voltage_next_sample_tick) >= 0x80000000UL)
  {
    return;
  }

  low_voltage_schedule_valid = 1U;
  low_voltage_next_sample_tick = now + POWER_LOW_SAMPLE_MS;
  if (Battery_ReadMillivolts(&voltage_mv) == 0U)
  {
    /* ADC 读取失败不是“低于 7 V”的证据，打断连续低计时；已锁存的 PB0 不释放。 */
    low_voltage_streak_active = 0U;
    low_voltage_streak_count = 0U;
    return;
  }

  if (voltage_mv < POWER_LOW_BATTERY_MV)
  {
    if (low_voltage_cutoff_latched == 0U)
    {
      /* 首次发现低压：单声提示并永久锁存 PB0；不改状态/PWM/布防/日志。 */
      low_voltage_cutoff_latched = 1U;
      RequestPowerCutoff();
      Buzzer_Alert(now, 1U);
    }
    if (low_voltage_streak_active == 0U)
    {
      low_voltage_streak_active = 1U;
      low_voltage_streak_count = 1U;
      low_voltage_streak_start_tick = now;
    }
    else if (low_voltage_streak_count < 255U)
    {
      low_voltage_streak_count++;
    }
    if (low_voltage_four_beep_done == 0U &&
        low_voltage_streak_count >= POWER_LOW_CONFIRM_SAMPLES &&
        (uint32_t)(now - low_voltage_streak_start_tick) >= POWER_LOW_CONFIRM_MS)
    {
      /* 从首次低起连续 4 次成功低采样且跨度至少 6 s，四声提示一次。 */
      low_voltage_four_beep_done = 1U;
      Buzzer_Alert(now, 4U);
    }
  }
  else
  {
    /* 任意一次成功读数 >=7 V 中断连续低计数；在读取失败处也已清零。 */
    low_voltage_streak_active = 0U;
    low_voltage_streak_count = 0U;
  }
}

void Power_CutOff(void)
{
  Buzzer_Silence();
  /* PB0 是保持型关机请求；如果外部板尚未切断，固件不继续恢复运行。 */
  RequestPowerCutoff();
  /* PB0 持续请求外部电源板断电。 */
  while (1)
  {
  }
}
