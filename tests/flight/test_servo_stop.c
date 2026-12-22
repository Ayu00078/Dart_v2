#include "servo_control.h"
#include "main.h"
#include "servo_limits.h"
#include <assert.h>
#include <string.h>

TIM_HandleTypeDef htim2,htim3;
/* 记录各定时器通道的停止次数，并逐一注入单路 PWM 停止失败。 */
static unsigned int stops[2][2];
static unsigned int fail_channel=4U;
void HAL_NVIC_SetPriority(unsigned int irq,unsigned int preempt,unsigned int sub)
{ (void)irq;(void)preempt;(void)sub; }
void HAL_NVIC_EnableIRQ(unsigned int irq) { (void)irq; }
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer,unsigned int channel)
{ (void)timer;(void)channel; return HAL_OK; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer) { (void)timer; return HAL_OK; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t value) { (void)value; }
uint32_t HAL_GetTick(void) { return 20U; }
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer,unsigned int channel)
{
  unsigned int index=(timer==&htim2)?0U:1U;
  stops[index][channel]++;
  if(index*2U+channel==fail_channel) return HAL_ERROR;
  timer->channel[channel]=0U;
  return HAL_OK;
}
static void CheckZeroApplied(void)
{
  /* 正常停止完成后，软件报告的四路实际脉宽都必须为零。 */
  uint16_t pulses[4]; unsigned int i;
  ServoControl_GetApplied(pulses,0,0);
  for(i=0U;i<4U;i++) assert(pulses[i]==0U);
}
int main(void)
{
  /* 先验证正常停机：四路各停一次，发布被拒绝且帧计数保持不变。 */
  ServoConfig config; uint16_t pulses[4]; uint32_t frame,after;
  const float deflect[4]={0.1f,0.1f,0.1f,0.1f}; unsigned int i;
  memset(&config,0,sizeof(config));
  for(i=0U;i<4U;i++)
  { config.trim_us[i]=(float)SERVO_PWM_CENTER_US;
    config.min_us[i]=1420.0f; config.max_us[i]=1820.0f;
    config.direction[i]=1.0f;
    config.us_per_rad_pos[i]=config.us_per_rad_neg[i]=400.0f;
    config.fin_min_rad[i]=-0.5f; config.fin_max_rad[i]=0.5f; }
  ServoControl_Init(&config);
  ServoControl_OnFrameStart();
  assert(ServoControl_Publish(deflect));
  ServoControl_GetApplied(pulses,&frame,0);
  assert(pulses[SERVO_RIGHT_UP]==SERVO_PWM_CENTER_US);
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
  for(fail_channel=0;fail_channel<4;fail_channel++)
  {
    /* 每次只让一路停止失败，确认故障路保持运行并持续报告停止失败。 */
    memset(stops,0,sizeof(stops));
    ServoControl_Init(&config);
    assert(ServoControl_Publish(deflect));
    ServoControl_OnFrameStart();
    assert(ServoControl_Publish(deflect));
    assert(!ServoControl_Stop());
    assert(!ServoControl_Publish(deflect));
    ServoControl_OnFrameStart();
    ServoControl_GetApplied(pulses,&after,0);
    assert(after==1U && !ServoControl_Stop());
    for(i=0;i<4;i++)
    {
      assert(stops[i/2][i%2]==1U && pulses[i]==SERVO_PWM_CENTER_US);
      assert(((i<2?htim2:htim3).channel[i%2]!=0U)==(i==fail_channel));
    }
  }
  return 0;
}
