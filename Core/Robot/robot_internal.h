#ifndef ROBOT_INTERNAL_H
#define ROBOT_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#define LINE_SENSOR_COUNT 5U
#define CONTROL_PERIOD_S 0.01f
#define ROBOT_CRUISE_SPEED_MPS 0.35f
#define WHEEL_SPACING_M 0.190f
#define WHEEL_DIAMETER_M 0.080f
#define LINE_SENSOR_D_M 0.183f

bool LineSensor_Init(void);
bool LineSensor_Read(uint16_t values[LINE_SENSOR_COUNT]);

bool LineError_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                         float *errorMeters);
bool LineError_SetCalibration(const uint16_t white[LINE_SENSOR_COUNT],
                              const uint16_t black[LINE_SENSOR_COUNT]);
/* Shared calibrated sensor helpers used by the fork navigation module. */
bool LineError_GetSignals(const uint16_t values[LINE_SENSOR_COUNT],
                          float signals[LINE_SENSOR_COUNT]);
bool LineError_CalculateRange(const uint16_t values[LINE_SENSOR_COUNT],
                              uint32_t first, uint32_t last,
                              float *errorMeters);

void ForkNavigation_Reset(void);
bool ForkNavigation_PatternConfirmed(const uint16_t values[LINE_SENSOR_COUNT]);
void ForkNavigation_Begin(void);
/* A true result may be a synthetic T3 handoff: only feed samples marked
   estimatorSampleValid into the estimator; reset history otherwise. */
bool ForkNavigation_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                              bool turnLeft, float *errorMeters,
                              bool *selectedSideSeen, bool *branchAcquired,
                              bool *estimatorSampleValid);
bool ForkNavigation_TimedOut(uint32_t elapsedMs);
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
/* Invalid inputs/computation reset history and return NAN; caller must stop. */
float LineLyapunov_Update(float errorMeters, float speedRefMps,
                          float leftRpm, float rightRpm, float periodSeconds);
/* Use the initial reference only until the distance-gated curvature window
   has enough samples; normal line following passes zero through Update. */
float LineLyapunov_UpdateWithInitialOmegaRef(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef);
float LineLyapunov_GetE3(void);
/* Filtered/bounded feedforward used by the control law. */
float LineLyapunov_GetOmegaRef(void);
bool LineLyapunov_HasOmegaRefEstimate(void);
/* Unfiltered equation (6.20), for diagnosing estimator noise. */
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
