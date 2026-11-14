#include "servo_control.h"
#include "main.h"
#include "servo_limits.h"
#include <assert.h>
#include <string.h>

TIM_HandleTypeDef htim2,htim3;
static unsigned int stops[2][2];
static unsigned int fail_first;
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t value) { (void)value; }
uint32_t HAL_GetTick(void) { return 20U; }
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer,unsigned int channel)
{
  unsigned int index=(timer==&htim2)?0U:1U;
  stops[index][channel]++;
  timer->channel[channel]=0U;
  if(fail_first) { fail_first=0U; return HAL_ERROR; }
  return HAL_OK;
}
static void CheckZeroApplied(void)
{
  uint16_t pulses[4]; unsigned int i;
  ServoControl_GetApplied(pulses,0,0);
  for(i=0U;i<4U;i++) assert(pulses[i]==0U);
}
int main(void)
{
  FlightConfig config; uint16_t pulses[4]; uint32_t frame,after;
  const float deflect[4]={0.1f,0.1f,0.1f,0.1f}; unsigned int i;
  memset(&config,0,sizeof(config));
  for(i=0U;i<4U;i++)
  { config.servo_trim_us[i]=(float)SERVO_PWM_CENTER_US;
    config.servo_direction[i]=1.0f;
    config.servo_us_per_rad_pos[i]=config.servo_us_per_rad_neg[i]=400.0f; }
  ServoControl_Init(&config);
  ServoControl_OnFrameStart();
  assert(ServoControl_Publish(deflect));
  ServoControl_GetApplied(pulses,&frame,0);
  assert(pulses[0]==SERVO_PWM_CENTER_US);
  assert(ServoControl_Stop());
  CheckZeroApplied();
  for(i=0U;i<2U;i++)
  { assert(stops[i][0]==1U && stops[i][1]==1U);
    assert((i?htim3:htim2).channel[0]==0U && (i?htim3:htim2).channel[1]==0U); }
  assert(!ServoControl_Publish(deflect));
  ServoControl_OnFrameStart();
  ServoControl_GetApplied(pulses,&after,0);
  assert(after==frame);
  CheckZeroApplied();
  assert(ServoControl_Stop());
  assert(stops[0][0]==1U && stops[1][1]==1U);
  ServoControl_Init(&config);
  fail_first=1U;
  assert(!ServoControl_Stop());
  assert(stops[0][0]==2U && stops[0][1]==2U && stops[1][0]==2U && stops[1][1]==2U);
  ServoControl_GetApplied(pulses,0,0);
  assert(pulses[0]==SERVO_PWM_CENTER_US);
  assert(!ServoControl_Stop());
  assert(!ServoControl_Publish(deflect));
  return 0;
}