#include <assert.h>
#include <stdint.h>

#include "../../Core/Robot/line_sensor.c"

ADC_HandleTypeDef hadc1;

static uint32_t tick;
static uint32_t dmaLength;
static uint32_t dmaStops;
static bool completeTransfer = true;

uint32_t HAL_GetTick(void)
{
  return tick++;
}

HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc)
{
  assert(adc == &hadc1);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *adc, uint32_t *buffer,
                                    uint32_t length)
{
  assert(adc == &hadc1);
  dmaLength = length;
  assert(length == 5U * 36U);
  uint16_t *samples = (uint16_t *)buffer;
  for (uint32_t scan = 0U; scan < 36U; ++scan)
  {
    for (uint32_t sensor = 0U; sensor < 5U; ++sensor)
    {
      samples[scan * 5U + sensor] = (uint16_t)(500U + sensor * 600U + scan);
    }
  }
  if (completeTransfer)
  {
    HAL_ADC_ConvCpltCallback(adc);
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *adc)
{
  assert(adc == &hadc1);
  ++dmaStops;
  return HAL_OK;
}

int main(void)
{
  uint16_t values[LINE_SENSOR_COUNT] = {0U};
  uint32_t sums[LINE_SENSOR_COUNT] = {0U};
  assert(LineSensor_Init());
  assert(LineSensor_ReadWithSums(values, sums));
  assert(dmaLength == 180U && dmaStops == 1U);
  for (uint32_t sensor = 0U; sensor < LINE_SENSOR_COUNT; ++sensor)
  {
    assert(values[sensor] == 517U + sensor * 600U);
    assert(sums[sensor] == 36U * (500U + sensor * 600U) + 630U);
  }

  completeTransfer = false;
  assert(!LineSensor_ReadWithSums(values, sums));
  assert(dmaStops == 2U);
  return 0;
}
