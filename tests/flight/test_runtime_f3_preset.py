"""主机侧验证舵机控制器：独立中点、每路限幅与 F3 整帧脉宽入口。

使用自定义的四路不同中点（不依赖默认宏值），通过真实 Module/servo_control.c
和与 test_servo_stop.c 相同的 mock HAL 验证每路独立换算/限幅、整帧原子提交、
F3 绝对脉宽钳位与停输出保护。
Run with: python -B -m unittest discover -s tests/flight -p 'test_runtime_*.py' -v
"""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]

C_TEST = r'''
#include <assert.h>
#include <string.h>
#include "servo_control.h"
#include "servo_limits.h"
#include "main.h"

TIM_HandleTypeDef htim2, htim3;

void HAL_NVIC_SetPriority(unsigned int irq, unsigned int preempt, unsigned int sub)
{ (void)irq; (void)preempt; (void)sub; }
void HAL_NVIC_EnableIRQ(unsigned int irq) { (void)irq; }
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, unsigned int channel)
{ (void)timer; (void)channel; return HAL_OK; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer) { (void)timer; return HAL_OK; }
uint32_t HAL_GetTick(void) { return 20U; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t value) { (void)value; }
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, unsigned int channel)
{ timer->channel[channel] = 0U; return HAL_OK; }

/* 四路故意取不同中点，验证代码确实按位置取各自 trim_us/min_us/max_us。 */
static const float test_center[SERVO_COUNT] = {1580.0f, 1620.0f, 1660.0f, 1600.0f};

static void frame(void) { ServoControl_OnFrameStart(); }
static uint16_t applied(ServoPosition position)
{
  uint16_t pulses[SERVO_COUNT];
  ServoControl_GetApplied(pulses, 0, 0);
  return pulses[position];
}
static uint16_t pin_pulse(ServoPosition position)
{
  switch (position)
  {
  case SERVO_RIGHT_UP: return (uint16_t)htim3.channel[TIM_CHANNEL_1];
  case SERVO_LEFT_UP: return (uint16_t)htim2.channel[TIM_CHANNEL_2];
  case SERVO_LEFT_DOWN: return (uint16_t)htim2.channel[TIM_CHANNEL_1];
  default: return (uint16_t)htim3.channel[TIM_CHANNEL_2];
  }
}
static void expect_applied(uint16_t a, uint16_t b, uint16_t c, uint16_t d)
{
  const uint16_t expected[SERVO_COUNT] = {a, b, c, d};
  unsigned int i;
  for (i = 0U; i < SERVO_COUNT; i++)
    assert(applied((ServoPosition)i) == expected[i]);
}
static void expect_pins(uint16_t a, uint16_t b, uint16_t c, uint16_t d)
{
  const uint16_t expected[SERVO_COUNT] = {a, b, c, d};
  unsigned int i;
  for (i = 0U; i < SERVO_COUNT; i++)
    assert(pin_pulse((ServoPosition)i) == expected[i]);
}
static void load_config(ServoConfig *config)
{
  unsigned int i;
  memset(config, 0, sizeof(*config));
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    config->trim_us[i] = test_center[i];
    config->min_us[i] = test_center[i] - (float)SERVO_PWM_MAX_DEVIATION_US;
    config->max_us[i] = test_center[i] + (float)SERVO_PWM_MAX_DEVIATION_US;
    config->us_per_rad_pos[i] = config->us_per_rad_neg[i] = SERVO_US_PER_RAD;
    config->direction[i] = 1.0f;
    config->fin_min_rad[i] = SERVO_FIN_MIN_RAD;
    config->fin_max_rad[i] = SERVO_FIN_MAX_RAD;
  }
}
static uint16_t clamp_cfg(uint32_t value, const ServoConfig *config, unsigned int index)
{
  uint32_t low = (uint32_t)(config->min_us[index] + 0.5f);
  uint32_t high = (uint32_t)(config->max_us[index] + 0.5f);
  if (value < low) value = low;
  if (value > high) value = high;
  return (uint16_t)value;
}

int main(void)
{
  ServoConfig config;
  static const float center_fin[SERVO_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
  uint16_t pulses[SERVO_COUNT];
  uint32_t before, after, edges[SERVO_COUNT];
  unsigned int i;
  /* 四个预设与越界值均按测试中点构造，不依赖生产默认中点。 */
  const uint32_t preset[SERVO_COUNT] = {(uint32_t)(test_center[SERVO_RIGHT_UP] + 90.0f),
                                        (uint32_t)(test_center[SERVO_LEFT_UP] - 40.0f),
                                        (uint32_t)(test_center[SERVO_LEFT_DOWN] + 30.0f),
                                        (uint32_t)(test_center[SERVO_RIGHT_DOWN] - 110.0f)};
  const uint32_t outside[SERVO_COUNT] = {1000U, 0U, 70000U, 4294967295U};
  const uint32_t second[SERVO_COUNT] = {(uint32_t)(test_center[SERVO_RIGHT_UP] + 120.0f),
                                        (uint32_t)(test_center[SERVO_LEFT_UP] - 100.0f),
                                        (uint32_t)(test_center[SERVO_LEFT_DOWN] + 150.0f),
                                        (uint32_t)(test_center[SERVO_RIGHT_DOWN] + 200.0f)};

  load_config(&config);
  ServoControl_Init(&config);
  frame();
  /* 1) 初始化/回中输出各自中点，不是四路共用值。 */
  expect_applied(1580U, 1620U, 1660U, 1600U);
  expect_pins(1580U, 1620U, 1660U, 1600U);

  /* 2) 台架入口按被操作位置自己的范围判定：1840 对 LU 合法（上限 1860），
   *    对 RU 非法（上限 1820）；且只改指定通道，其余通道保持已生效值。 */
  assert(!ServoControl_SetPulse(SERVO_RIGHT_UP, 1840U));
  assert(ServoControl_SetPulse(SERVO_RIGHT_UP, 1630U));
  frame(); frame();
  expect_applied(1630U, 1620U, 1660U, 1600U);
  assert(ServoControl_SetPulse(SERVO_LEFT_UP, 1840U));
  frame(); frame();
  expect_applied(1630U, 1840U, 1660U, 1600U);
  assert(!ServoControl_SetPulse(SERVO_LEFT_UP, 1870U));
  assert(ServoControl_Publish(center_fin));
  frame(); frame();
  expect_applied(1580U, 1620U, 1660U, 1600U);

  /* 3) 四路不同脉宽整帧排队：帧边界前 applied 与比较值都不变；一次帧边界后
   *    四路 CCR 同批变为预设值；再跨一次帧边界 applied 才全部读到预设值。 */
  ServoControl_GetApplied(pulses, &before, 0);
  assert(ServoControl_PublishPulseUS(preset));
  expect_applied(1580U, 1620U, 1660U, 1600U);
  expect_pins(1580U, 1620U, 1660U, 1600U);
  ServoControl_GetApplied(pulses, &after, 0);
  assert(after == before);
  frame();
  expect_applied(1580U, 1620U, 1660U, 1600U);
  expect_pins(1670U, 1580U, 1690U, 1490U);
  frame();
  expect_applied(1670U, 1580U, 1690U, 1490U);
  expect_pins(1670U, 1580U, 1690U, 1490U);

  /* 4) 越界值按各路的 min_us/max_us 钳位（四路范围互不相同），边界值原样通过。 */
  assert(ServoControl_PublishPulseUS(outside));
  frame(); frame();
  for (i = 0U; i < SERVO_COUNT; i++)
    assert(applied((ServoPosition)i) == clamp_cfg(outside[i], &config, i));
  expect_applied(1340U, 1380U, 1900U, 1840U);
  edges[SERVO_RIGHT_UP] = (uint32_t)(config.min_us[SERVO_RIGHT_UP] + 0.5f);
  edges[SERVO_LEFT_UP] = (uint32_t)(config.min_us[SERVO_LEFT_UP] + 0.5f);
  edges[SERVO_LEFT_DOWN] = (uint32_t)(config.max_us[SERVO_LEFT_DOWN] + 0.5f);
  edges[SERVO_RIGHT_DOWN] = (uint32_t)(config.max_us[SERVO_RIGHT_DOWN] + 0.5f);
  assert(ServoControl_PublishPulseUS(edges));
  frame(); frame();
  expect_applied(1340U, 1380U, 1900U, 1840U);
  expect_pins(1340U, 1380U, 1900U, 1840U);

  /* 5) 原 ServoControl_Publish(全零舵角) 回各自的 trim_us，而不是共用值；
   *    且预设不会残留成任何一路的独立状态。 */
  assert(ServoControl_PublishPulseUS(second));
  frame(); frame();
  expect_applied(1700U, 1520U, 1810U, 1800U);
  assert(ServoControl_Publish(center_fin));
  frame();
  expect_pins(1580U, 1620U, 1660U, 1600U);
  frame();
  expect_applied(1580U, 1620U, 1660U, 1600U);
  expect_pins(1580U, 1620U, 1660U, 1600U);

  /* 6) 空指针与停输出后调用必须拒绝，且不能把已停止的四路重新排队。 */
  assert(!ServoControl_PublishPulseUS(0));
  assert(ServoControl_PublishPulseUS(second));
  frame(); frame();
  expect_applied(1700U, 1520U, 1810U, 1800U);
  assert(ServoControl_Stop());
  expect_applied(0U, 0U, 0U, 0U);
  assert(!ServoControl_PublishPulseUS(preset));
  frame();
  expect_applied(0U, 0U, 0U, 0U);
  expect_pins(0U, 0U, 0U, 0U);
  return 0;
}
'''


class F3PresetHost(unittest.TestCase):
    """编译生产舵机控制器，验证独立中点、每路范围与 F3 整帧入口。"""

    @classmethod
    def setUpClass(cls):
        gcc = shutil.which('gcc')
        if not gcc:
            raise RuntimeError('GCC is required for host servo tests')
        tmp = tempfile.TemporaryDirectory(prefix='dart-f3-preset-')
        cls.addClassCleanup(tmp.cleanup)
        cfile = pathlib.Path(tmp.name) / 'f3_preset.c'
        cls.exe = pathlib.Path(tmp.name) / 'f3_preset.exe'
        cfile.write_text(C_TEST, encoding='utf-8')
        command = [gcc, '-std=c99', '-Itests/flight/servo_mock', '-ICore/Inc', '-IApp',
                   '-IService', '-IModule', '-IAlgorithm', str(cfile),
                   'Module/servo_control.c', '-o', str(cls.exe)]
        subprocess.run(command, cwd=ROOT, check=True)

    def test_atomic_clamped_preset_and_stop(self):
        result = subprocess.run([str(self.exe)], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
