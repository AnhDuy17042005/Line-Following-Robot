#include "robot_internal.h"

#include <stddef.h>

/* Dải calibration rộng có thể khiến line rõ nhưng chỉ phủ một phần sensor cho giá trị dưới 0.5. */
#define MIN_LINE_SIGNAL 0.5f
#define MIN_PARTIAL_LINE_SIGNAL 0.10f
#define MIN_PARTIAL_LINE_ADC 100

static uint16_t adcWhite[LINE_SENSOR_COUNT];
static uint16_t adcBlack[LINE_SENSOR_COUNT];
static bool calibrationReady;
/* Trên robot này, T1 nằm bên phải và T5 nằm bên trái. */
static const float sensorPositionMm[LINE_SENSOR_COUNT] = {
  -30.0f, -15.0f, 0.0f, 15.0f, 30.0f
};

static float LineError_Signal(uint16_t value, uint32_t index)
{
  float signal = (float)((int32_t)value - adcWhite[index]) /
                 (float)(adcBlack[index] - adcWhite[index]);
  if (signal < 0.0f)
  {
    return 0.0f;
  }
  return signal > 1.0f ? 1.0f : signal;
}

bool LineError_GetSignals(const uint16_t values[LINE_SENSOR_COUNT],
                          float signals[LINE_SENSOR_COUNT])
{
  if (!calibrationReady || values == NULL || signals == NULL)
  {
    return false;
  }
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    signals[index] = LineError_Signal(values[index], index);
  }
  return true;
}

bool LineError_CalculateRange(const uint16_t values[LINE_SENSOR_COUNT],
                              uint32_t first, uint32_t last,
                              float *errorMeters)
{
  if (!calibrationReady || values == NULL || errorMeters == NULL)
  {
    return false;
  }

  float signalSum = 0.0f;
  float weightedPositionMm = 0.0f;
  bool partialLineSeen = false;
  for (uint32_t index = first; index <= last; ++index)
  {
    int32_t contrast = (int32_t)values[index] - adcWhite[index];
    float signal = LineError_Signal(values[index], index);
    if (signal >= MIN_PARTIAL_LINE_SIGNAL &&
        contrast >= MIN_PARTIAL_LINE_ADC)
    {
      partialLineSeen = true;
    }
    signalSum += signal;
    weightedPositionMm += sensorPositionMm[index] * signal;
  }

  if (signalSum < MIN_LINE_SIGNAL && !partialLineSeen)
  {
    return false;
  }
  *errorMeters = (weightedPositionMm / signalSum) * 0.001f;
  return true;
}

bool LineError_SetCalibration(const uint16_t white[LINE_SENSOR_COUNT],
                              const uint16_t black[LINE_SENSOR_COUNT])
{
  if (white == NULL || black == NULL)
  {
    return false;
  }
  for (uint32_t index = 0; index < LINE_SENSOR_COUNT; ++index)
  {
    if (white[index] > 4095U || black[index] > 4095U ||
        black[index] < white[index] + 20U)
    {
      return false;
    }
  }
  for (uint32_t index = 0; index < LINE_SENSOR_COUNT; ++index)
  {
    adcWhite[index] = white[index];
    adcBlack[index] = black[index];
  }
  calibrationReady = true;
  return true;
}

bool LineError_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                         float *errorMeters)
{
  return LineError_CalculateRange(values, 0U, LINE_SENSOR_COUNT - 1U,
                                  errorMeters);
}
