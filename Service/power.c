#include "power.h"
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

static PowerButtonState power_button_state;
static uint32_t power_button_tick;
static uint32_t power_beep_tick;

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

void Power_CutOff(void)
{
  Buzzer_Silence();
  /* PB0 是保持型关机请求；如果外部板尚未切断，固件不继续恢复运行。 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  /* PB0 持续请求外部电源板断电。 */
  while (1)
  {
  }
}
