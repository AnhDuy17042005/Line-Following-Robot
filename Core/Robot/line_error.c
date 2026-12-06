#include "robot_internal.h"

#include <stddef.h>

/* Repo AGV_ROBOT: LINE_DETECT_THRESHOLD=350/1000,
   LINE_SOFT_WEIGHT=1 và LINE_SOFT_FLOOR=50/1000. */
#define LINE_DETECT_THRESHOLD 350U
#define LINE_SOFT_FLOOR 50U
#define LINE_POSITION_EMA_ALPHA 0.55f
/* Mẫu line yếu nhưng chỉ chiếm 1–2 mắt: giữ controller hoạt động liên tục. */
#define LINE_PARTIAL_THRESHOLD 100U
#define LINE_PARTIAL_MIN_ADC 100U
#define LINE_PARTIAL_MAX_EYES 2U

static uint16_t adcWhite[LINE_SENSOR_COUNT];
static uint16_t adcBlack[LINE_SENSOR_COUNT];
static bool calibrationReady;
static bool positionFilterReady;
static uint32_t filterFirst;
static uint32_t filterLast;
static float filteredPositionUnits;
static float filteredBranchPositionMeters;
static bool filterUsesBranch;
/* Trên robot này, T1 nằm bên phải và T5 nằm bên trái. */
static const int16_t sensorPositionUnits[LINE_SENSOR_COUNT] = {
  -2000, -1000, 0, 1000, 2000
};

void LineError_ResetFilter(void)
{
  positionFilterReady = false;
  filteredPositionUnits = 0.0f;
  filteredBranchPositionMeters = 0.0f;
  filterUsesBranch = false;
}

/* Repo mẫu chuẩn hóa từ tổng ADC, trước khi chia lấy trung bình ADC nguyên. */
static uint16_t LineError_NormalizeSum(uint32_t sum, uint32_t count,
                                       uint32_t index)
{
  int64_t numerator = ((int64_t)sum - (int64_t)adcWhite[index] * count) * 1000;
  int64_t denominator =
      ((int64_t)adcBlack[index] - (int64_t)adcWhite[index]) * count;
  int64_t signal = numerator / denominator;
  if (signal < 0)
  {
    return 0U;
  }
  return signal > 1000 ? 1000U : (uint16_t)signal;
}

static bool LineError_PartialSeen(const uint32_t sums[LINE_SENSOR_COUNT],
                                  uint32_t count,
                                  const uint16_t signals[LINE_SENSOR_COUNT])
{
  uint32_t weakEyes = 0U;
  bool sufficientContrast = false;
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    if (signals[index] >= LINE_PARTIAL_THRESHOLD)
    {
      ++weakEyes;
      if ((int64_t)sums[index] - (int64_t)adcWhite[index] * count >=
          (int64_t)LINE_PARTIAL_MIN_ADC * count)
      {
        sufficientContrast = true;
      }
    }
  }
  return sufficientContrast && weakEyes <= LINE_PARTIAL_MAX_EYES;
}

bool LineError_HasPartialLine(const uint16_t values[LINE_SENSOR_COUNT])
{
  if (!calibrationReady || values == NULL)
  {
    return false;
  }
  uint16_t signals[LINE_SENSOR_COUNT];
  uint32_t sums[LINE_SENSOR_COUNT];
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    sums[index] = values[index];
    signals[index] = LineError_NormalizeSum(sums[index], 1U, index);
  }
  return LineError_PartialSeen(sums, 1U, signals);
}

/* Các ngưỡng nhiệm vụ và nhánh rẽ tiếp tục dùng giá trị trung bình ADC hiện có. */
static float LineError_AnalogSignal(uint16_t value, uint32_t index)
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
    signals[index] = LineError_AnalogSignal(values[index], index);
  }
  return true;
}

static bool LineError_CalculateNormalized(
    const uint16_t signals[LINE_SENSOR_COUNT], uint32_t first, uint32_t last,
    bool partialSeen, float *errorMeters)
{
  uint32_t contributionSum = 0U;
  int32_t weightedPosition = 0;
  bool lineSeen = false;
  for (uint32_t index = first; index <= last; ++index)
  {
    uint16_t signal = signals[index];
    if (signal >= LINE_DETECT_THRESHOLD)
    {
      lineSeen = true;
    }
    uint32_t contribution = signal > LINE_SOFT_FLOOR ?
                            signal - LINE_SOFT_FLOOR : 0U;
    contributionSum += contribution;
    weightedPosition += sensorPositionUnits[index] * (int32_t)contribution;
  }

  if ((!lineSeen && !partialSeen) || contributionSum == 0U)
  {
    LineError_ResetFilter();
    return false;
  }
  int32_t rawPosition = weightedPosition / (int32_t)contributionSum;
  /* Như repo mẫu: mẫu hợp lệ đầu tiên dùng vị trí tức thời; các mẫu kế tiếp
     được lọc EMA. Đổi từ 5 mắt sang cặp mắt nhánh hoặc ngược lại thì đổi mốc
     đo, nên không nối hai lịch sử vị trí khác nhau. */
  if (!positionFilterReady || filterUsesBranch ||
      filterFirst != first || filterLast != last)
  {
    filteredPositionUnits = (float)rawPosition;
    filterUsesBranch = false;
    filterFirst = first;
    filterLast = last;
    positionFilterReady = true;
  }
  else
  {
    filteredPositionUnits += LINE_POSITION_EMA_ALPHA *
                             ((float)rawPosition - filteredPositionUnits);
  }
  *errorMeters = (float)(int32_t)filteredPositionUnits * 0.000015f;
  return true;
}

/* Giữ nguyên phép tính nhánh rẽ hiện có; chỉ đường 5 mắt dùng số nguyên repo mẫu. */
static bool LineError_CalculateBranch(const uint16_t values[LINE_SENSOR_COUNT],
                                      uint32_t first, uint32_t last,
                                      float *errorMeters)
{
  float contributionSum = 0.0f;
  float weightedPositionMm = 0.0f;
  bool lineSeen = false;
  for (uint32_t index = first; index <= last; ++index)
  {
    float signal = LineError_AnalogSignal(values[index], index);
    if (signal >= 0.35f)
    {
      lineSeen = true;
    }
    float contribution = signal > 0.05f ? signal - 0.05f : 0.0f;
    contributionSum += contribution;
    weightedPositionMm += (float)sensorPositionUnits[index] *
                          0.015f * contribution;
  }
  if (!lineSeen || contributionSum <= 0.0f)
  {
    LineError_ResetFilter();
    return false;
  }
  float rawPositionMeters = (weightedPositionMm / contributionSum) * 0.001f;
  if (!positionFilterReady || !filterUsesBranch ||
      filterFirst != first || filterLast != last)
  {
    filteredBranchPositionMeters = rawPositionMeters;
    filterFirst = first;
    filterLast = last;
    filterUsesBranch = true;
    positionFilterReady = true;
  }
  else
  {
    filteredBranchPositionMeters += LINE_POSITION_EMA_ALPHA *
                                    (rawPositionMeters - filteredBranchPositionMeters);
  }
  *errorMeters = filteredBranchPositionMeters;
  return true;
}

bool LineError_CalculateRange(const uint16_t values[LINE_SENSOR_COUNT],
                              uint32_t first, uint32_t last,
                              float *errorMeters)
{
  if (!calibrationReady || values == NULL || errorMeters == NULL ||
      first > last || last >= LINE_SENSOR_COUNT)
  {
    LineError_ResetFilter();
    return false;
  }
  if (first != 0U || last != LINE_SENSOR_COUNT - 1U)
  {
    return LineError_CalculateBranch(values, first, last, errorMeters);
  }
  uint16_t signals[LINE_SENSOR_COUNT];
  uint32_t sums[LINE_SENSOR_COUNT];
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    sums[index] = values[index];
    signals[index] = LineError_NormalizeSum(sums[index], 1U, index);
  }
  return LineError_CalculateNormalized(signals, first, last,
                                        LineError_PartialSeen(sums, 1U, signals),
                                        errorMeters);
}

bool LineError_CalculateSums(const uint32_t sums[LINE_SENSOR_COUNT],
                             float *errorMeters)
{
  if (!calibrationReady || sums == NULL || errorMeters == NULL)
  {
    LineError_ResetFilter();
    return false;
  }
  uint16_t signals[LINE_SENSOR_COUNT];
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    signals[index] =
        LineError_NormalizeSum(sums[index], LINE_ADC_OVERSAMPLE, index);
  }
  return LineError_CalculateNormalized(signals, 0U, LINE_SENSOR_COUNT - 1U,
                                        LineError_PartialSeen(
                                            sums, LINE_ADC_OVERSAMPLE, signals),
                                        errorMeters);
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
  LineError_ResetFilter();
  return true;
}

bool LineError_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                         float *errorMeters)
{
  return LineError_CalculateRange(values, 0U, LINE_SENSOR_COUNT - 1U,
                                  errorMeters);
}
