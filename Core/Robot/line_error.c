#include "robot_internal.h"

#include <stddef.h>

#define LINE_DETECT_THRESHOLD 350U              // Primary threshold for confirming line presence.
#define LINE_SOFT_FLOOR 50U                     // Signals from 0 to 50 do not contribute to the centroid.
#define LINE_POSITION_EMA_ALPHA 0.55f           // EMA: 55% new position + 45% history.
/* A weak line occupying only 1-2 sensors keeps the controller active. */
#define LINE_PARTIAL_THRESHOLD 100U
#define LINE_PARTIAL_MIN_ADC 100U
#define LINE_PARTIAL_MAX_EYES 2U

static uint16_t adcWhite[LINE_SENSOR_COUNT];    // Individual white reference for each sensor.
static uint16_t adcBlack[LINE_SENSOR_COUNT];    // Individual black reference for each sensor.
static bool calibrationReady;
static bool positionFilterReady;
static uint32_t filterFirst;
static uint32_t filterLast;
static float filteredPositionUnits;
static float filteredBranchPositionMeters;
static bool filterUsesBranch;
/* On this robot, T1 is on the right and T5 is on the left.
 * T1..T5 correspond to -30, -15, 0, +15, +30 mm; one unit below is 0.015 mm.
 */
static const int16_t sensorPositionUnits[LINE_SENSOR_COUNT] = {
  -2000, -1000, 0, 1000, 2000
};

/* Forward declarations keep the main e2 calculation first. */
static uint16_t LineError_NormalizeSum(uint32_t sum, uint32_t count,
                                       uint32_t index);
static bool LineError_CalculateNormalized(
    const uint16_t signals[LINE_SENSOR_COUNT], uint32_t first, uint32_t last,
    bool partialSeen, float *errorMeters);
static bool LineError_PartialSeen(const uint32_t sums[LINE_SENSOR_COUNT],
                                  uint32_t count,
                                  const uint16_t signals[LINE_SENSOR_COUNT]);
static bool LineError_CalculateBranch(const uint16_t values[LINE_SENSOR_COUNT],
                                      uint32_t first, uint32_t last,
                                      float *errorMeters);
static float LineError_AnalogSignal(uint16_t value, uint32_t index);

/* ----- 1. Five-sensor tracking: ADC sums -> normalization -> centroid -> EMA -> e2 [m] -----
 * sums[i] is the sum of 36 samples of sensor i from LineSensor_ReadWithSums.
 * Return false if uncalibrated, inputs are invalid, or no line is detected; callers must check.
 */
bool LineError_CalculateSums(const uint32_t sums[LINE_SENSOR_COUNT],
                             float *errorMeters)
{
  if (!calibrationReady || sums == NULL || errorMeters == NULL)
  {
    LineError_ResetFilter();
    return false;
  }
  /* ----- Normalize each sensor using the sum of its 36 ADC samples ----- */
  uint16_t signals[LINE_SENSOR_COUNT];
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    signals[index] =
        LineError_NormalizeSum(sums[index], LINE_ADC_OVERSAMPLE, index);
  }
  /* ----- Calculate e2 from all five sensors, including the weak-line detection result ----- */
  return LineError_CalculateNormalized(signals, 0U, LINE_SENSOR_COUNT - 1U,
                                        LineError_PartialSeen(
                                            sums, LINE_ADC_OVERSAMPLE, signals),
                                        errorMeters);
}

/* ----- 2. Normalize each sensor to 0..1000 using its own white/black references -----
 * signal = 1000 * (sum - white * N) / ((black - white) * N), clamped to 0..1000.
 * Keep ADC sums to avoid losing precision through integer averaging before normalization.
 */
static uint16_t LineError_NormalizeSum(uint32_t sum, uint32_t count,
                                       uint32_t index)
{
  /* ----- Scale the signal to 0..1000 using white and black references ----- */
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

/* ----- 3. Calculate the line centroid from sensor contributions, apply EMA, and convert to meters ----- */
static bool LineError_CalculateNormalized(
    const uint16_t signals[LINE_SENSOR_COUNT], uint32_t first, uint32_t last,
    bool partialSeen, float *errorMeters)
{
  uint32_t contributionSum = 0U;                // Sum of sensor contributions.
  int32_t weightedPosition = 0;                 // Sum of each sensor position multiplied by its contribution.
  bool lineSeen = false;
  for (uint32_t index = first; index <= last; ++index)
  {
    uint16_t signal = signals[index];

    /* ----- The detection threshold determines validity; it does not binarize the weights ----- */
    if (signal >= LINE_DETECT_THRESHOLD)
    {
      lineSeen = true;
    }
    /* ----- Calculate this sensor's contribution to line position ----- */
    uint32_t contribution;
    if (signal > LINE_SOFT_FLOOR)
    {
        contribution = signal - LINE_SOFT_FLOOR;
    }
    else
    {
        contribution = 0U;
    }

    contributionSum += contribution;
    weightedPosition += sensorPositionUnits[index] * (int32_t)contribution;
  }

  /* ----- No detected line or zero total weight: do not return e2 ----- */
  if ((!lineSeen && !partialSeen) || contributionSum == 0U)
  {
    LineError_ResetFilter();
    return false;
  }
  /* ----- Centroid = sum(position x weight) / sum(weight); integer division discards the fraction ----- */
  int32_t rawPosition = weightedPosition / (int32_t)contributionSum;
  /* ---------- */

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
    /* ----- EMA: new filtered position = old filtered position + 0.55 x (raw - old filtered) ----- */
    filteredPositionUnits += LINE_POSITION_EMA_ALPHA *
                             ((float)rawPosition - filteredPositionUnits);
  }
  /* ----- Truncate the filtered fraction and convert to meters; positive toward T5, negative toward T1 ----- */
  *errorMeters = (float)(int32_t)filteredPositionUnits * 0.000015f;
  return true;
}

/* ----- 4. Weak-line detection: 1-2 sensors >= 100/1000, with at least one >= white + 100 ADC -----
 * This permits e2 calculation when no sensor reaches the primary threshold of 350/1000.
 */
static bool LineError_PartialSeen(const uint32_t sums[LINE_SENSOR_COUNT],
                                  uint32_t count,
                                  const uint16_t signals[LINE_SENSOR_COUNT])
{
  uint32_t weakEyes = 0U;
  bool sufficientContrast = false;
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    // Count all sensors reaching 100/1000, not only those with sufficient ADC contrast.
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
  // sufficientContrast already guarantees at least one sensor meets both conditions.
  return sufficientContrast && weakEyes <= LINE_PARTIAL_MAX_EYES;
}

/* ----- Calculate line error from mean ADC values within [first, last] -----
 * values: mean ADC of all five sensors; indices 0..4 correspond to T1..T5.
 * first, last: inclusive sensor range.
 * All five sensors use the main algorithm; a subset uses the branch algorithm.
 * Return true with a valid e2 [m] in *errorMeters;
 * the caller may use the result only when true is returned.
 */
bool LineError_CalculateRange(const uint16_t values[LINE_SENSOR_COUNT],
                              uint32_t first, uint32_t last,
                              float *errorMeters)
{
  /* Uncalibrated references, null pointers, or an invalid range prevent e2 calculation. */
  if (!calibrationReady || values == NULL || errorMeters == NULL ||
      first > last || last >= LINE_SENSOR_COUNT)
  {
    // Clear EMA history so the next valid sample does not reuse an old position.
    LineError_ResetFilter();
    return false;
  }
  /* A subset of T1..T5: calculate only on the selected group; e.g. 2..4 means T3..T5. */
  if (first != 0U || last != LINE_SENSOR_COUNT - 1U)
  {
    return LineError_CalculateBranch(values, first, last, errorMeters);
  }
  /* All five sensors: normalize each to 0..1000 using its own white/black references. */
  uint16_t signals[LINE_SENSOR_COUNT];          // Normalized signals.
  uint32_t sums[LINE_SENSOR_COUNT];             // ADC copy for sharing the sum-based helper functions.
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    sums[index] = values[index];
    // count = 1U because the input is already a mean ADC value, not the sum of 36 samples.
    signals[index] = LineError_NormalizeSum(sums[index], 1U, index);
  }
  /* PartialSeen detects weak line on 1-2 sensors to supplement line validity.
   * CalculateNormalized calculates the centroid, applies EMA, and writes e2 [m] to *errorMeters.
   */
  return LineError_CalculateNormalized(signals, first, last,
                                        LineError_PartialSeen(sums, 1U, signals),
                                        errorMeters);
}

/* ----- Branch path: normalize to 0..1, calculate the selected-group centroid, and apply EMA -----
 * This path uses floating point, a 0.35 detection threshold, and a 0.05 contribution floor.
 * It does not apply the five-sensor path's weak-line condition.
 */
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

/* Normalize mean ADC to 0..1 for mission and fork recognition. */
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

/* Convenience wrapper for mean ADC values of all five sensors. */
bool LineError_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                         float *errorMeters)
{
  return LineError_CalculateRange(values, 0U, LINE_SENSOR_COUNT - 1U,
                                  errorMeters);
}

/* Detect weak line from mean ADC using the same criteria as the ADC-sum path. */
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

/* Expose all five 0..1 signals to recognition modules. */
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

/* ----- Accept and validate calibration references, then enable line-position calculation ----- */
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

/* Clear filter history; the next valid line sample immediately adopts the new position. */
void LineError_ResetFilter(void)
{
  positionFilterReady = false;
  filteredPositionUnits = 0.0f;
  filteredBranchPositionMeters = 0.0f;
  filterUsesBranch = false;
}
