#include "battery.h"
#include "adc.h"

#define BATTERY_ADC_SAMPLE_COUNT 4U
#define BATTERY_ADC_FULL_SCALE 4095U
#define BATTERY_ADC_REFERENCE_MV 3300U
#define BATTERY_DIVIDER_RATIO 4U

/* 取四次 ADC 样本的平均值，按 12 位满量程、3.3 V 参考和 1:4 分压还原电池端电压。 */
uint8_t Battery_ReadMillivolts(uint32_t *voltage_mv)
{
  uint32_t sum = 0U;
  uint32_t i;

  if (voltage_mv == NULL) return 0U;
  /* HAL ADC 是轮询接口，每次转换都设置有限超时并在每条路径停止 ADC。 */
  for (i = 0U; i < BATTERY_ADC_SAMPLE_COUNT; i++)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
      (void)HAL_ADC_Stop(&hadc1);
      return 0U;
    }
    if (HAL_ADC_PollForConversion(&hadc1, 1U) != HAL_OK)
    {
      (void)HAL_ADC_Stop(&hadc1);
      return 0U;
    }
    sum += HAL_ADC_GetValue(&hadc1);
    if (HAL_ADC_Stop(&hadc1) != HAL_OK) return 0U;
  }
  /* 加满量程的一半后再除，实现整数四舍五入而不是直接截断。 */
  *voltage_mv = (((sum / BATTERY_ADC_SAMPLE_COUNT) * BATTERY_ADC_REFERENCE_MV * BATTERY_DIVIDER_RATIO) +
                 (BATTERY_ADC_FULL_SCALE / 2U)) /
                BATTERY_ADC_FULL_SCALE;
  return 1U;
}
