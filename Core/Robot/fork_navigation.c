/*
 * Reference replacement for Core/Robot/fork_navigation.c.
 * Copy together with main_ref.c and robot_internal_ref.h (see HUONG_DAN.txt).
 *
 * Group-selection principle adapted from NgHungFl/AGV_ROBOT, commit
 * 4be563439009c9be1daf5629512c019af1eba666, BSP/Line_Sensor/line_sensor.c.
 * This implementation keeps LineRobot's controller, geometry and sign:
 * T1 is RIGHT, T5 is LEFT; positive error/yaw points LEFT; error is in metres.
 * No Lyapunov equations, gains, estimator or actuator model are changed.
 */
#include "robot_internal.h"

#include <math.h>
#include <stddef.h>

#define FORK_PATTERN_TICKS 1U
#define FORK_SPEED_MPS ROBOT_CRUISE_SPEED_MPS
#define FORK_MAX_YAW_RAD_S 1.2f
#define FORK_ACQUIRED_TICKS 1U

/* Keep this robot's existing fork detection, including the outer sensors. */
#define FORK_SIDE_SIGNAL 0.35f
#define FORK_CENTER_WHITE_MAX 0.20f

/* The reference repo groups consecutive sensors at 350/1000 and weights
 * their signal above a 50/1000 floor. No extra position filter is added. */
#define FORK_GROUP_SIGNAL 0.35f
#define FORK_SOFT_FLOOR 0.05f
#define FORK_GROUP_MAX_SENSORS 3

static const float forkSensorPositionM[LINE_SENSOR_COUNT] = {
  -0.030f, -0.015f, 0.0f, 0.015f, 0.030f
};

static uint8_t patternTicks;
static uint8_t acquiredTicks;
static bool sideSeen;
static bool branchSelectionActive;
static bool exitWarmup;

void ForkNavigation_Reset(void)
{
  patternTicks = 0U;
  acquiredTicks = 0U;
  sideSeen = false;
  branchSelectionActive = false;
  exitWarmup = false;
}

bool ForkNavigation_IsActive(void)
{
  return branchSelectionActive;
}

bool ForkNavigation_PatternConfirmed(const uint16_t values[LINE_SENSOR_COUNT])
{
  float signal[LINE_SENSOR_COUNT];
  if (!LineError_GetSignals(values, signal))
  {
    patternTicks = 0U;
    return false;
  }
  float right = fmaxf(signal[0], signal[1]);
  float left = fmaxf(signal[3], signal[4]);
  if (left >= FORK_SIDE_SIGNAL && right >= FORK_SIDE_SIGNAL &&
      signal[2] <= FORK_CENTER_WHITE_MAX)
  {
    if (patternTicks < FORK_PATTERN_TICKS)
    {
      ++patternTicks;
    }
  }
  else
  {
    patternTicks = 0U;
  }
  return patternTicks >= FORK_PATTERN_TICKS;
}

void ForkNavigation_Begin(void)
{
  acquiredTicks = 0U;
  sideSeen = false;
  branchSelectionActive = true;
  exitWarmup = false;
}

void ForkNavigation_InvalidateSample(void)
{
  patternTicks = 0U;
  acquiredTicks = 0U;
  /* An ADC/timing gap must not erase the chosen route. Reset() still clears
   * it on initialization or the existing five-white-sample pause/recovery. */
}

bool ForkNavigation_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                              bool turnLeft, float *errorMeters,
                              bool *selectedSideSeen, bool *branchAcquired,
                              bool *estimatorSampleValid)
{
  if (errorMeters == NULL || selectedSideSeen == NULL ||
      branchAcquired == NULL || estimatorSampleValid == NULL)
  {
    return false;
  }
  *selectedSideSeen = false;
  *branchAcquired = false;
  *estimatorSampleValid = false;

  float signal[LINE_SENSOR_COUNT];
  if (!LineError_GetSignals(values, signal))
  {
    return false;
  }

  int first = -1;
  int last = -1;
  int start = -1;
  unsigned groupCount = 0U;
  for (int index = 0; index <= (int)LINE_SENSOR_COUNT; ++index)
  {
    bool active = index < (int)LINE_SENSOR_COUNT &&
                  signal[index] >= FORK_GROUP_SIGNAL;
    if (active && start < 0)
    {
      start = index;
    }
    else if (!active && start >= 0)
    {
      ++groupCount;
      /* Indices increase from RIGHT to LEFT on this robot.
       * LEFT keeps the last group; RIGHT keeps the first group. */
      if (first < 0 || turnLeft)
      {
        first = start;
        last = index - 1;
      }
      start = -1;
    }
  }
  if (first < 0)
  {
    return false; /* No measurement: never feed a synthetic zero to Lyapunov. */
  }

  /* Acquisition is only a mission/log milestone, not a change of sensor
   * selector: declare it once the only visible group includes T3. */
  *branchAcquired = groupCount == 1U && first <= 2 && last >= 2;

  if (last - first + 1 > FORK_GROUP_MAX_SENSORS)
  {
    if (turnLeft)
    {
      first = last - FORK_GROUP_MAX_SENSORS + 1;
    }
    else
    {
      last = first + FORK_GROUP_MAX_SENSORS - 1;
    }
  }

  float total = 0.0f;
  float weighted = 0.0f;
  for (int index = first; index <= last; ++index)
  {
    float contribution = fmaxf(signal[index] - FORK_SOFT_FLOOR, 0.0f);
    total += contribution;
    weighted += forkSensorPositionM[index] * contribution;
    if ((turnLeft && index > 2) || (!turnLeft && index < 2))
    {
      *selectedSideSeen = true;
    }
  }
  if (!(total > 0.0f) || !isfinite(total) || !isfinite(weighted))
  {
    return false;
  }

  /* A single coordinate system is used before, during and after the fork.
   * In particular, there is no +/-15 mm offset at the inner sensor. */
  *errorMeters = weighted / total;
  *estimatorSampleValid = true; /* T3 is a real measurement here as well. */
  return true;
}

bool ForkNavigation_AdvanceAcquisition(bool selectedSideSeen,
                                       bool branchAcquired)
{
  if (selectedSideSeen)
  {
    sideSeen = true;
  }
  if (sideSeen && branchAcquired)
  {
    if (acquiredTicks < FORK_ACQUIRED_TICKS)
    {
      ++acquiredTicks;
    }
  }
  else
  {
    acquiredTicks = 0U;
  }
  return acquiredTicks >= FORK_ACQUIRED_TICKS;
}

float ForkNavigation_SpeedMps(void)
{
  return FORK_SPEED_MPS;
}

void ForkNavigation_BeginExit(void)
{
  exitWarmup = true;
  /* Keep branchSelectionActive: the group follows the line back to T3. */
}

float ForkNavigation_UpdateYaw(float errorMeters, bool estimatorSampleValid,
                               bool turnLeft,
                               float leftRpm, float rightRpm,
                               float periodSeconds)
{
  (void)turnLeft; /* Route direction is expressed by the selected measurement. */
  if (!estimatorSampleValid)
  {
    LineLyapunov_Reset();
    return 0.0f;
  }
  /* Exactly the normal line-following entry point of the existing model.
   * Only the imposed colour-based initial curvature is removed. The model
   * continues to estimate omega_R using its unchanged equations. */
  float yawRate = LineLyapunov_Update(errorMeters, FORK_SPEED_MPS,
                                      leftRpm, rightRpm, periodSeconds);
  if (!isfinite(yawRate))
  {
    return yawRate;
  }
  return fminf(FORK_MAX_YAW_RAD_S,
               fmaxf(-FORK_MAX_YAW_RAD_S, yawRate));
}

float ForkNavigation_UpdateExitYaw(float errorMeters, bool turnLeft,
                                   float speedMps, float leftRpm,
                                   float rightRpm, float periodSeconds)
{
  (void)turnLeft;
  bool warmingUp = exitWarmup;
  float yawRate = LineLyapunov_Update(errorMeters, speedMps, leftRpm,
                                      rightRpm, periodSeconds);
  if (!isfinite(yawRate))
  {
    return yawRate;
  }
  if (LineLyapunov_HasOmegaRefEstimate())
  {
    exitWarmup = false;
  }
  /* Retain the existing 1.2 rad/s exit cap until an estimate is available,
   * without reinitializing the estimator or injecting a fixed turn. */
  return warmingUp ? fminf(FORK_MAX_YAW_RAD_S,
                           fmaxf(-FORK_MAX_YAW_RAD_S, yawRate)) : yawRate;
}