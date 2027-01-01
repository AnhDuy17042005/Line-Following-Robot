#ifndef ROBOT_INTERNAL_H
#define ROBOT_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#define LINE_SENSOR_COUNT 5U
#define LINE_ADC_OVERSAMPLE 36U
#define CONTROL_PERIOD_S 0.01f
#define ROBOT_CRUISE_SPEED_MPS 0.80f
#define WHEEL_SPACING_M 0.190f
#define WHEEL_DIAMETER_M 0.080f
#define LINE_SENSOR_D_M 0.183f

bool LineSensor_Init(void);
bool LineSensor_Read(uint16_t values[LINE_SENSOR_COUNT]);
/* One DMA batch: values for calibration/UART; sums preserve precision for normalization. */
bool LineSensor_ReadWithSums(uint16_t values[LINE_SENSOR_COUNT],
                             uint32_t sums[LINE_SENSOR_COUNT]);

bool LineError_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                         float *errorMeters);
bool LineError_CalculateSums(const uint32_t sums[LINE_SENSOR_COUNT],
                             float *errorMeters);
bool LineError_HasPartialLine(const uint16_t values[LINE_SENSOR_COUNT]);
void LineError_ResetFilter(void);
bool LineError_SetCalibration(const uint16_t white[LINE_SENSOR_COUNT],
                              const uint16_t black[LINE_SENSOR_COUNT]);
/* Calibrated-sensor helpers shared with branch navigation. */
bool LineError_GetSignals(const uint16_t values[LINE_SENSOR_COUNT],
                          float signals[LINE_SENSOR_COUNT]);
bool LineError_CalculateRange(const uint16_t values[LINE_SENSOR_COUNT],
                              uint32_t first, uint32_t last,
                              float *errorMeters);

void ForkNavigation_Reset(void);
bool ForkNavigation_PatternConfirmed(const uint16_t values[LINE_SENSOR_COUNT]);
void ForkNavigation_Begin(void);

/* Missing/late samples must not join separated branch-confirmation streaks. */
void ForkNavigation_InvalidateSample(void);
/*
 * A true result can represent a synthetic T3 handoff sample.
 * Feed the estimator only when estimatorSampleValid=true.
 */
bool ForkNavigation_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                              bool turnLeft, float *errorMeters,
                              bool *selectedSideSeen, bool *branchAcquired,
                              bool *estimatorSampleValid);
bool ForkNavigation_AdvanceAcquisition(bool selectedSideSeen,
                                       bool branchAcquired);
float ForkNavigation_SpeedMps(void);
void ForkNavigation_BeginExit(void);
float ForkNavigation_UpdateYaw(float errorMeters, bool estimatorSampleValid,
                               bool turnLeft,
                               float leftRpm, float rightRpm,
                               float periodSeconds);
float ForkNavigation_UpdateExitYaw(float errorMeters, bool turnLeft,
                                   float speedMps, float leftRpm,
                                   float rightRpm, float periodSeconds);

void LineLyapunov_Reset(void);
/* Invalid inputs/calculations reset history and return NAN; the caller skips the new command. */
float LineLyapunov_Update(float errorMeters, float speedRefMps,
                          float leftRpm, float rightRpm, float periodSeconds);

/* Use the initial reference until the distance-based curvature window has enough
   samples, then transition toward measured curvature using the configured tau;
   for normal line following, pass zero through Update. */
float LineLyapunov_UpdateWithInitialOmegaRef(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef);
/* Hold the feedforward and e3* reference during branch capture; e3 and curvature
   estimation still update. Reset history when returning to five-sensor line measurements. */
float LineLyapunov_UpdateWithFixedOmegaRef(float errorMeters,
                                           float speedRefMps,
                                           float leftRpm, float rightRpm,
                                           float periodSeconds,
                                           float fixedOmegaRef);
float LineLyapunov_GetE3(void);
/* Filtered/limited feedforward used in the control law. */
float LineLyapunov_GetOmegaRef(void);
bool LineLyapunov_HasOmegaRefEstimate(void);
/* Unfiltered value from equation (6.20), for diagnosing estimator noise. */
float LineLyapunov_GetOmegaRefRaw(void);

void SpeedPi_Reset(void);
void SpeedPi_Update(float leftSetRpm, float rightSetRpm,
                    float leftMeasuredRpm, float rightMeasuredRpm,
                    float periodSeconds, float *leftDutyPercent,
                    float *rightDutyPercent);

bool Motor_Init(void);
void Motor_Stop(void);
void Motor_ReadEncoderCounts(uint16_t *leftCount, uint16_t *rightCount);
void Motor_ReadSpeed(float periodSeconds, float *leftRpm, float *rightRpm);
void Motor_ResetDistance(void);
float Motor_GetDistanceMm(void);
void Motor_GetTravelCounts(int32_t *leftCounts, int32_t *rightCounts);
void Motor_GetDriveState(uint32_t *leftPwmPercent,
                         uint32_t *rightPwmPercent, bool *standbyEnabled);
void Motor_SetDuty(float leftDutyPercent, float rightDutyPercent);

#endif
