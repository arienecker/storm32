#include "battery.h"

extern ADC_HandleTypeDef hadc1;

#define BATTERY_ADC_REF_MV 3300U
#define BATTERY_ADC_MAX_COUNTS 4095U
#define BATTERY_DIVIDER_HIGH_OHMS 10000U
#define BATTERY_DIVIDER_LOW_OHMS 1500U
#define BATTERY_FULL_SCALE_MV \
  ((BATTERY_ADC_REF_MV * (BATTERY_DIVIDER_HIGH_OHMS + BATTERY_DIVIDER_LOW_OHMS)) / BATTERY_DIVIDER_LOW_OHMS)

uint16_t Battery_ReadRaw(void)
{
  uint16_t raw = 0U;

  if (HAL_ADC_Start(&hadc1) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK)
    {
      raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    (void)HAL_ADC_Stop(&hadc1);
  }

  return raw;
}

uint16_t Battery_RawToMillivolts(uint16_t raw)
{
  uint32_t millivolts = ((uint32_t)raw * BATTERY_FULL_SCALE_MV) + (BATTERY_ADC_MAX_COUNTS / 2U);

  millivolts /= BATTERY_ADC_MAX_COUNTS;

  return (uint16_t)millivolts;
}
