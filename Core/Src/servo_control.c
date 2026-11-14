#include "servo_control.h"
#include "servo_limits.h"
#include "flight_math.h"
#include "main.h"

static volatile uint16_t pending[4];
static volatile uint16_t applied[4];
static volatile uint16_t queued[4];
static volatile uint8_t pending_ready;
static volatile uint8_t output_enabled;
static volatile uint8_t stop_ok;
static volatile uint32_t frame_count;
static volatile uint32_t frame_tick_ms;
static FlightConfig servo_config;

/* pending 在控制循环写入，queued 在 PWM 帧边界提交，applied 用于日志和模型反馈。 */

static uint32_t Lock(void)
{
  uint32_t p=__get_PRIMASK(); __disable_irq(); return p;
}
static void Unlock(uint32_t p) { __set_PRIMASK(p); }

void ServoControl_Init(const FlightConfig *c)
{
  uint8_t i;
  if(!c) return;
  servo_config=*c; pending_ready=0U; output_enabled=1U; stop_ok=1U; frame_count=0UL;
  for(i=0U;i<4U;i++) pending[i]=applied[i]=queued[i]=(uint16_t)SERVO_PWM_CENTER_US;
  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,queued[0]);
  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,queued[1]);
  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,queued[2]);
  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,queued[3]);
}

uint8_t ServoControl_Publish(const float fin[4])
{
  uint16_t pulse[4]; uint8_t i; uint32_t p;
  if(!fin) return 0U;
  for(i=0U;i<4U;i++)
  {
    float us=servo_config.servo_trim_us[i] + servo_config.servo_direction[i]*fin[i]*
      ((fin[i]>=0.0f)?servo_config.servo_us_per_rad_pos[i]:servo_config.servo_us_per_rad_neg[i]);
    if(!FlightMath_IsFinite(us) || us<(float)SERVO_PWM_MIN_US-0.05f ||
       us>(float)SERVO_PWM_MAX_US+0.05f) return 0U;
    if(us<(float)SERVO_PWM_MIN_US) us=(float)SERVO_PWM_MIN_US;
    if(us>(float)SERVO_PWM_MAX_US) us=(float)SERVO_PWM_MAX_US;
    pulse[i]=(uint16_t)(us+0.5f);
  }
  p=Lock();
  if(!output_enabled) { Unlock(p); return 0U; }
  for(i=0U;i<4U;i++) pending[i]=pulse[i];
  pending_ready=1U;
  Unlock(p);
  return 1U;
}

uint8_t ServoControl_Stop(void)
{
  uint32_t p=Lock(); uint8_t i,ok=1U;
  if(!output_enabled) { uint8_t result=stop_ok; Unlock(p); return result; }
  output_enabled=0U; pending_ready=0U;
  if(HAL_TIM_PWM_Stop(&htim2,TIM_CHANNEL_1)!=HAL_OK) ok=0U;
  if(HAL_TIM_PWM_Stop(&htim2,TIM_CHANNEL_2)!=HAL_OK) ok=0U;
  if(HAL_TIM_PWM_Stop(&htim3,TIM_CHANNEL_1)!=HAL_OK) ok=0U;
  if(HAL_TIM_PWM_Stop(&htim3,TIM_CHANNEL_2)!=HAL_OK) ok=0U;
  stop_ok=ok;
  for(i=0U;i<4U;i++) pending[i]=0U;
  if(ok) for(i=0U;i<4U;i++) queued[i]=applied[i]=0U;
  Unlock(p);
  return ok;
}

void ServoControl_OnFrameStart(void)
{
  uint32_t p=Lock();
  if(!output_enabled) { Unlock(p); return; }
  applied[0]=queued[0]; applied[1]=queued[1];
  applied[2]=queued[2]; applied[3]=queued[3];
  frame_count++;
  frame_tick_ms=HAL_GetTick();
  if(pending_ready)
  {
    queued[0]=pending[0]; queued[1]=pending[1];
    queued[2]=pending[2]; queued[3]=pending[3]; pending_ready=0U;
  }
  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,queued[0]);
  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,queued[1]);
  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,queued[2]);
  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,queued[3]);
  Unlock(p);
}

void ServoControl_GetApplied(uint16_t pulse[4],uint32_t *seq,uint32_t *tick)
{
  uint32_t p; uint8_t i; if(!pulse) return;
  p=Lock(); for(i=0U;i<4U;i++) pulse[i]=applied[i];
  if(seq) *seq=frame_count;
  if(tick) *tick=frame_tick_ms;
  Unlock(p);
}
