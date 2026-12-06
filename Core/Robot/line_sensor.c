#include "main.h"
#include "robot_internal.h"

#include <stddef.h>

extern ADC_HandleTypeDef hadc1;

/* ADC 12 MHz, 5 kênh × 36 lượt × (239.5 + 12.5) chu kỳ ≈ 3.8 ms. */
#define LINE_ADC_TIMEOUT_MS 6U

static uint16_t adcScans[LINE_SENSOR_COUNT * LINE_ADC_OVERSAMPLE];
static volatile bool sampleReady;

bool LineSensor_Init(void)
{
  sampleReady = false;
  return HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
}

bool LineSensor_ReadWithSums(uint16_t values[LINE_SENSOR_COUNT],
                             uint32_t sums[LINE_SENSOR_COUNT])
{
  if (values == NULL || sums == NULL)
  {
    return false;
  }
  sampleReady = false;
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcScans,
                        LINE_SENSOR_COUNT * LINE_ADC_OVERSAMPLE) != HAL_OK)
  {
    return false;
  }

  uint32_t startMs = HAL_GetTick();
  while (!sampleReady && HAL_GetTick() - startMs < LINE_ADC_TIMEOUT_MS)
  {
  }

  bool ready = sampleReady;
  if (HAL_ADC_Stop_DMA(&hadc1) != HAL_OK || !ready)
  {
    return false;
  }

  for (uint32_t index = 0; index < LINE_SENSOR_COUNT; ++index)
  {
    uint32_t sum = 0U;
    for (uint32_t scan = 0U; scan < LINE_ADC_OVERSAMPLE; ++scan)
    {
      sum += adcScans[scan * LINE_SENSOR_COUNT + index];
    }
    sums[index] = sum;
    values[index] = (uint16_t)(sum / LINE_ADC_OVERSAMPLE);
  }
  return true;
}

bool LineSensor_Read(uint16_t values[LINE_SENSOR_COUNT])
{
  uint32_t sums[LINE_SENSOR_COUNT];
  return LineSensor_ReadWithSums(values, sums);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
  if (adc == &hadc1)
  {
    sampleReady = true;
  }
}
