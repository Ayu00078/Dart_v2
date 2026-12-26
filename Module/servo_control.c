#include "servo_control.h"
#include "servo_limits.h"
#include "flight_math.h"
#include "main.h"

static volatile uint16_t pending[SERVO_COUNT];
static volatile uint16_t applied[SERVO_COUNT];
static volatile uint16_t queued[SERVO_COUNT];
static volatile uint8_t pending_ready;
static volatile uint8_t output_enabled;
static volatile uint8_t stop_ok;
static volatile uint32_t frame_count;
static volatile uint32_t frame_tick_ms;
static ServoConfig servo_config;

/* 所有通道写入都经过此处。TIM2 的更新事件同步 TIM3，比较寄存器在下帧生效。 */
static void WriteFrame(void)
{
  /* 数组索引沿用日志兼容顺序 RU/LU/LD/RD；物理 PWM 通道在此明确映射。 */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, queued[SERVO_LEFT_DOWN]);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, queued[SERVO_LEFT_UP]);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, queued[SERVO_RIGHT_UP]);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, queued[SERVO_RIGHT_DOWN]);
}

static uint32_t Lock(void)
{
  /* 保存原中断屏蔽状态，Unlock 恢复原状，允许在已关闭中断的上下文嵌套调用。 */
  uint32_t p = __get_PRIMASK();
  __disable_irq();
  return p;
}
static void Unlock(uint32_t p)
{
  __set_PRIMASK(p);
}

void ServoControl_Init(const ServoConfig *c)
{
  /* pending 是软件刚发布的目标，queued 等待 PWM 更新，applied 已跨过帧边界生效。 */
  uint8_t i;
  if (!c) return;
  servo_config = *c;
  pending_ready = 0U;
  output_enabled = 1U;
  stop_ok = 1U;
  frame_count = 0UL;
  for (i = 0U; i < SERVO_COUNT; i++)
    pending[i] = applied[i] = queued[i] = (uint16_t)(servo_config.trim_us[i] + 0.5f);
  WriteFrame();
}

uint8_t ServoControl_Start(void)
{
  /* TIM3 先作为同步从端运行；TIM2 主帧启动后提供周期中断和同步源。 */
  /* 先启动从定时器，再启动主定时器和帧更新中断。 */
  HAL_NVIC_SetPriority(TIM2_IRQn, 0U, 0U);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  return HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) == HAL_OK &&
         HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) == HAL_OK &&
         HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) == HAL_OK &&
         HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) == HAL_OK && HAL_TIM_Base_Start_IT(&htim2) == HAL_OK;
}

uint8_t ServoControl_SetPulse(ServoPosition position, uint16_t pulse_us)
{
  uint16_t current[SERVO_COUNT];
  float fin[SERVO_COUNT];
  uint8_t i;
  /* 脉宽先反算为相对该路独立中点的角度，用现有已生效值构造一整帧再统一走 Publish。 */
  if ((unsigned)position >= SERVO_COUNT) return 0U;
  if ((float)pulse_us < servo_config.min_us[position] || (float)pulse_us > servo_config.max_us[position])
    return 0U;
  /* 台架单路命令仍按整帧提交，未指定的通道沿用当前已生效值。 */
  ServoControl_GetApplied(current, 0, 0);
  current[position] = pulse_us;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    float delta = (float)current[i] - servo_config.trim_us[i];
    float scale = delta * servo_config.direction[i] >= 0.0f ? servo_config.us_per_rad_pos[i]
                                                            : servo_config.us_per_rad_neg[i];
    fin[i] = delta / (servo_config.direction[i] * scale);
  }
  if (fin[position] < servo_config.fin_min_rad[position] ||
      fin[position] > servo_config.fin_max_rad[position])
    return 0U;
  return ServoControl_Publish(fin);
}

uint8_t ServoControl_Publish(const float fin[SERVO_COUNT])
{
  uint16_t pulse[SERVO_COUNT];
  uint8_t i;
  uint32_t p;
  if (!fin) return 0U;
  /* 先在临界区外计算并校验所有通道；只有四路全有效时才替换 pending 整帧。 */
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    float low = servo_config.min_us[i];
    float high = servo_config.max_us[i];
    float us = servo_config.trim_us[i] +
               servo_config.direction[i] * fin[i] *
                   ((fin[i] >= 0.0f) ? servo_config.us_per_rad_pos[i] : servo_config.us_per_rad_neg[i]);
    /* 每路按自己的中点 ± 共用幅度校验收紧/钳位；容差与钳位方式保持原样。 */
    if (!FlightMath_IsFinite(us) || us < low - 0.05f || us > high + 0.05f)
      return 0U;
    if (us < low) us = low;
    if (us > high) us = high;
    pulse[i] = (uint16_t)(us + 0.5f);
  }
  p = Lock();
  if (!output_enabled)
  {
    Unlock(p);
    return 0U;
  }
  for (i = 0U; i < SERVO_COUNT; i++)
    pending[i] = pulse[i];
  pending_ready = 1U;
  Unlock(p);
  return 1U;
}

uint8_t ServoControl_PublishPulseUS(const uint32_t pulse_us[SERVO_COUNT])
{
  uint16_t pulse[SERVO_COUNT];
  uint8_t i;
  uint32_t p;
  if (!pulse_us) return 0U;
  /* F3 初始姿态按绝对脉宽设置（不随中点宏改数值）；按该路中点派生的软件行程
   * 逐路钳位，再整帧排队。 */
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    uint32_t low = (uint32_t)(servo_config.min_us[i] + 0.5f);
    uint32_t high = (uint32_t)(servo_config.max_us[i] + 0.5f);
    uint32_t us = pulse_us[i];
    if (us < low) us = low;
    if (us > high) us = high;
    pulse[i] = (uint16_t)us;
  }
  p = Lock();
  if (!output_enabled)
  {
    Unlock(p);
    return 0U;
  }
  for (i = 0U; i < SERVO_COUNT; i++)
    pending[i] = pulse[i];
  pending_ready = 1U;
  Unlock(p);
  return 1U;
}

uint8_t ServoControl_Stop(void)
{
  uint32_t p = Lock();
  uint8_t i, ok = 1U;
  if (!output_enabled)
  {
    uint8_t result = stop_ok;
    Unlock(p);
    return result;
  }
  /* 先封锁后续发布再停四路；即使某一路 HAL 失败，也继续尝试其余通道。 */
  output_enabled = 0U;
  pending_ready = 0U;
  if (HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1) != HAL_OK) ok = 0U;
  if (HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2) != HAL_OK) ok = 0U;
  if (HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1) != HAL_OK) ok = 0U;
  if (HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_2) != HAL_OK) ok = 0U;
  stop_ok = ok;
  for (i = 0U; i < SERVO_COUNT; i++)
    pending[i] = 0U;
  if (ok)
    for (i = 0U; i < SERVO_COUNT; i++)
      queued[i] = applied[i] = 0U;
  Unlock(p);
  return ok;
}

void ServoControl_OnFrameStart(void)
{
  uint8_t i;
  uint32_t p = Lock();
  if (!output_enabled)
  {
    Unlock(p);
    return;
  }
  /* 先记录刚生效的上一帧，再接收主循环发布的新目标，不能把两者混入同一条日志。 */
  /* 该中断表示上一帧现在生效；随后才将 pending 送入 queued/CCR。 */
  for (i = 0U; i < SERVO_COUNT; i++)
    applied[i] = queued[i];
  frame_count++;
  frame_tick_ms = HAL_GetTick();
  if (pending_ready)
  {
    for (i = 0U; i < SERVO_COUNT; i++)
      queued[i] = pending[i];
    pending_ready = 0U;
  }
  WriteFrame();
  Unlock(p);
}

void ServoControl_GetApplied(uint16_t pulse[SERVO_COUNT], uint32_t *seq, uint32_t *tick)
{
  uint32_t p;
  uint8_t i;
  if (!pulse) return;
  p = Lock();
  for (i = 0U; i < SERVO_COUNT; i++)
    pulse[i] = applied[i];
  if (seq) *seq = frame_count;
  if (tick) *tick = frame_tick_ms;
  Unlock(p);
}
