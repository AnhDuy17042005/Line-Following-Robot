#include "main.h"
#include "robot_internal.h"

#include <stddef.h>

extern ADC_HandleTypeDef hadc1;

/* 12 MHz ADC, 5 channels x 36 scans x (239.5 + 12.5) cycles, approximately 3.8 ms. */
#define LINE_ADC_TIMEOUT_MS 6U

/* 180-value buffer: [T1,T2,T3,T4,T5] repeated for 36 scans.
 * Sensor index in a scan is at scan * 5 + index.
 */
static uint16_t adcScans[LINE_SENSOR_COUNT * LINE_ADC_OVERSAMPLE];
static volatile bool sampleReady;               // DMA interrupt completion flag; the polling loop rereads this flag.

/* ----- Main function: collect 36 scans of five sensors using ADC + DMA, then process each sensor ----- */
bool LineSensor_ReadWithSums(uint16_t values[LINE_SENSOR_COUNT],
                             uint32_t sums[LINE_SENSOR_COUNT])
{
  /* ----- Validate output arrays before starting acquisition ----- */
  if (values == NULL || sums == NULL)
  {
    return false;
  }
  /* ----- Clear the previous flag and collect 5 x 36 = 180 readings into the buffer ----- */
  sampleReady = false;
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcScans,
                        LINE_SENSOR_COUNT * LINE_ADC_OVERSAMPLE) != HAL_OK)
  {
    return false;
  }

  /* ----- Wait at most 6 ms for completion; do not process the buffer during acquisition ----- */
  uint32_t startMs = HAL_GetTick();
  while (!sampleReady && HAL_GetTick() - startMs < LINE_ADC_TIMEOUT_MS)
  {
  }

  /* ----- Capture completion and stop ADC/DMA before processing ----- */
  bool ready = sampleReady;
  if (HAL_ADC_Stop_DMA(&hadc1) != HAL_OK || !ready)
  {
    return false;                               // No new result if stopping fails or the buffer is incomplete.
  }

  /* ----- Extract each sensor's 36 samples to calculate its sum and mean ----- */
  for (uint32_t index = 0; index < LINE_SENSOR_COUNT; ++index)
  {
    uint32_t sum = 0U;                          // Separate sum for sensor index; restart when moving to the next sensor.
    for (uint32_t scan = 0U; scan < LINE_ADC_OVERSAMPLE; ++scan)
    {
      // Keep index fixed and advance scan: samples from the same sensor are five elements apart.
      sum += adcScans[scan * LINE_SENSOR_COUNT + index];
    }
    sums[index] = sum;                          // Keep the sum so e2 normalization does not lose precision by dividing by 36 first.

    // Mean of 36 samples for calibration/UART; integer division discards the fraction.
    values[index] = (uint16_t)(sum / LINE_ADC_OVERSAMPLE);
  }
  return true;
}

/* ----- Calibration needs only five means; use the same acquisition process above ----- */
bool LineSensor_Read(uint16_t values[LINE_SENSOR_COUNT])
{
  uint32_t sums[LINE_SENSOR_COUNT];
  return LineSensor_ReadWithSums(values, sums);
}

/* ----- Initialization helper: ADC hardware calibration, separate from white/black references ----- */
bool LineSensor_Init(void)
{
  sampleReady = false;
  return HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
}

/* ----- HAL callback after DMA writes all 180 values; only set the completion flag ----- */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
  if (adc == &hadc1)
  {
    sampleReady = true;
  }
}
