#include "buzzer.h"
#include "tim.h"

#define ARM_BEEP_LENGTH_MS 150U
#define ARM_BEEP_INTERVAL_MS 300U
#define ARM_BEEP_TOTAL_MS (ARM_BEEP_INTERVAL_MS + ARM_BEEP_LENGTH_MS)

#define BUZZER_LOW_PULSE 10U
#define BUZZER_MEDIUM_PULSE 20U
#define BUZZER_HIGH_PULSE 40U

#define POWER_RELEASE_BEEP_MS 100U
#define EFFECT_BEEP_LENGTH_MS 180U
#define EFFECT_BEEP_INTERVAL_MS 300U
#define ALERT_BEEP_LENGTH_MS 150U
#define ALERT_BEEP_INTERVAL_MS 150U
#define ALERT_BEEP_PERIOD_MS (ALERT_BEEP_LENGTH_MS + ALERT_BEEP_INTERVAL_MS)

static uint8_t buzzer_ready;

static uint32_t arm_beep_tick;
static uint8_t arm_beep_active;
static uint32_t alert_beep_tick;
static uint8_t alert_beep_count;
static uint8_t alert_beep_active;

/* 上电双响在 IMU 初始化前完成。启动失败时不能继续操作 TIM4。 */
void Buzzer_Init(void)
{
  /* 上电提示发生在 IMU 初始化之前；启动失败由统一 Error_Handler 收尾。 */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, BUZZER_MEDIUM_PULSE);
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  buzzer_ready = 1U;
  HAL_Delay(ARM_BEEP_LENGTH_MS);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
  HAL_Delay(ARM_BEEP_INTERVAL_MS - ARM_BEEP_LENGTH_MS);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, BUZZER_MEDIUM_PULSE);
  HAL_Delay(ARM_BEEP_LENGTH_MS);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
}

void Buzzer_Arm(uint32_t now)
{
  arm_beep_tick = now;
  arm_beep_active = 1U;
}

void Buzzer_CancelArm(void)
{
  arm_beep_active = 0U;
}

void Buzzer_Alert(uint32_t now, uint8_t beep_count)
{
  /* 低电压提示的固定模式优先于布防双响；取消布防提示，确保单声/四声不混音。 */
  if (beep_count == 0U) return;
  if (beep_count > 4U) beep_count = 4U;
  arm_beep_active = 0U;
  alert_beep_tick = now;
  alert_beep_count = beep_count;
  alert_beep_active = 1U;
}

void Buzzer_Silence(void)
{
  if (buzzer_ready) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
}

static uint32_t ShutdownBeepPulse(uint32_t elapsed)
{
  static const uint32_t decreasing_pulses[3] = {BUZZER_HIGH_PULSE, BUZZER_MEDIUM_PULSE,
                                                BUZZER_LOW_PULSE};
  /* 三个提示音幅值逐次降低；每段仅在 interval 中的有效脉冲窗口输出。 */
  uint32_t beep_index = elapsed / EFFECT_BEEP_INTERVAL_MS;

  if ((beep_index >= 3U) || ((elapsed % EFFECT_BEEP_INTERVAL_MS) >= EFFECT_BEEP_LENGTH_MS))
  {
    return 0U;
  }

  return decreasing_pulses[beep_index];
}

/* 手动关机提示 > 低电压提示 > 布防提示；全部按绝对时间非阻塞推进。 */
void Buzzer_Update(uint32_t now, BuzzerMode mode, uint32_t elapsed_ms)
{
  /* 所有提示均用比较寄存器改变音量/开关，不调用 Delay。 */
  uint32_t pulse;
  if (mode == BUZZER_RELEASE)
    pulse = elapsed_ms < POWER_RELEASE_BEEP_MS ? BUZZER_HIGH_PULSE : 0U;
  else if (mode == BUZZER_SHUTDOWN)
    pulse = ShutdownBeepPulse(elapsed_ms);
  else if (alert_beep_active != 0U)
  {
    uint32_t elapsed = (uint32_t)(now - alert_beep_tick);
    if (elapsed >= (uint32_t)alert_beep_count * ALERT_BEEP_PERIOD_MS)
    {
      alert_beep_active = 0U;
      pulse = 0U;
    }
    else
    {
      pulse = ((elapsed % ALERT_BEEP_PERIOD_MS) < ALERT_BEEP_LENGTH_MS)
                  ? BUZZER_HIGH_PULSE
                  : 0U;
    }
  }
  else if (arm_beep_active != 0U)
  {
    uint32_t elapsed = (uint32_t)(now - arm_beep_tick);
    if (elapsed < ARM_BEEP_TOTAL_MS)
    {
      pulse = ((elapsed < ARM_BEEP_LENGTH_MS) ||
               ((elapsed >= ARM_BEEP_INTERVAL_MS) && (elapsed < ARM_BEEP_TOTAL_MS)))
                  ? BUZZER_HIGH_PULSE
                  : 0U;
    }
    else
    {
      arm_beep_active = 0U;
      pulse = 0U;
    }
  }
  else
  {
    pulse = 0U;
  }

  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse);
}
