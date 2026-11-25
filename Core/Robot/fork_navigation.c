#include "robot_internal.h"

#include <math.h>
#include <stddef.h>

#define FORK_PATTERN_TICKS 3U
#define FORK_SPEED_MPS ROBOT_CRUISE_SPEED_MPS
#define FORK_MAX_YAW_RAD_S 1.0f

/* R = 0.50 m, giving 0.70 rad/s at the shared 0.35 m/s cruise speed.
   The fork yaw command remains subject to FORK_MAX_YAW_RAD_S. */
#define FORK_INITIAL_CURVATURE_INV_M 2.00f
#define FORK_ACQUIRED_TICKS 5U
#define FORK_TIMEOUT_MS 12000U

#define FORK_SIDE_SIGNAL 0.35f
#define FORK_CENTER_WHITE_MAX 0.20f
#define FORK_BRANCH_CENTER_SIGNAL 0.35f
#define FORK_BRANCH_INNER_SIGNAL 0.25f
#define FORK_OPPOSITE_WHITE_MAX 0.20f

static uint8_t patternTicks;
static uint8_t acquiredTicks;
static bool sideSeen;
static bool exitWarmup;

void ForkNavigation_Reset(void)
{
  patternTicks = 0U;
  acquiredTicks = 0U;
  sideSeen = false;
  exitWarmup = false;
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
  /* The split is recognized only when both sides see black and T3 sees white. */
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
  exitWarmup = false;
}

bool ForkNavigation_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                              bool turnLeft, float *errorMeters,
                              bool *selectedSideSeen, bool *branchAcquired,
                              bool *estimatorSampleValid)
{
  if (estimatorSampleValid == NULL)
  {
    return false;
  }
  *estimatorSampleValid = false;
  if (errorMeters == NULL || selectedSideSeen == NULL || branchAcquired == NULL)
  {
    return false;
  }
  float signal[LINE_SENSOR_COUNT];
  if (!LineError_GetSignals(values, signal))
  {
    return false;
  }

  uint32_t innerIndex = turnLeft ? 3U : 1U;
  uint32_t outerIndex = turnLeft ? 4U : 0U;
  float selectedInner = signal[innerIndex];
  float selectedOuter = signal[outerIndex];
  float oppositeInner = signal[turnLeft ? 1U : 3U];
  float oppositeOuter = signal[turnLeft ? 0U : 4U];
  *selectedSideSeen = selectedInner >= 0.25f || selectedOuter >= 0.25f;
  bool centerSeen = signal[2] >= FORK_BRANCH_CENTER_SIGNAL;
  bool oppositeClear = oppositeInner < FORK_OPPOSITE_WHITE_MAX &&
                       oppositeOuter < FORK_OPPOSITE_WHITE_MAX;

  /* During the turn only the two sensors on the chosen side steer the robot.
     The inner sensor is the zero-error reference; the outer sensor steers
     farther into the chosen branch. */
  bool selectedLineValid = LineError_CalculateRange(values,
                                                    turnLeft ? 3U : 0U,
                                                    turnLeft ? 4U : 1U,
                                                    errorMeters);
  /* Do not hand off while the chosen line is still on the outermost sensor:
     the normal follower would reset its curvature history at e2 = +/-30 mm. */
  *branchAcquired = oppositeClear &&
                    (selectedInner >= FORK_BRANCH_INNER_SIGNAL || centerSeen);
  if (selectedLineValid)
  {
    *errorMeters -= turnLeft ? 0.015f : -0.015f;
    *estimatorSampleValid = true;
    return true;
  }

  /* The branch can move from the side pair onto T3 before confirmation ends.
     T3 is used only for the handoff; opposite-side sensors never steer. */
  if (centerSeen && oppositeClear)
  {
    *errorMeters = 0.0f;
    return true;
  }
  return false;
}

bool ForkNavigation_TimedOut(uint32_t elapsedMs)
{
  return elapsedMs >= FORK_TIMEOUT_MS;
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
}

static float ForkNavigation_InitialOmegaRef(bool turnLeft, float speedMps)
{
  return (turnLeft ? 1.0f : -1.0f) *
         speedMps * FORK_INITIAL_CURVATURE_INV_M;
}

float ForkNavigation_UpdateYaw(float errorMeters, bool estimatorSampleValid,
                               bool turnLeft,
                               float leftRpm, float rightRpm,
                               float periodSeconds)
{
  if (!estimatorSampleValid)
  {
    /* A T3-only handoff is synthetic, not a measured lateral error. */
    LineLyapunov_Reset();
    return 0.0f;
  }
  float yawRate = LineLyapunov_UpdateWithInitialOmegaRef(
      errorMeters, FORK_SPEED_MPS, leftRpm, rightRpm, periodSeconds,
      ForkNavigation_InitialOmegaRef(turnLeft, FORK_SPEED_MPS));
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
  bool warmingUp = exitWarmup;
  float yawRate = warmingUp ? LineLyapunov_UpdateWithInitialOmegaRef(
      errorMeters, speedMps, leftRpm, rightRpm, periodSeconds,
      ForkNavigation_InitialOmegaRef(turnLeft, speedMps)) :
      LineLyapunov_Update(errorMeters, speedMps, leftRpm, rightRpm,
                          periodSeconds);
  if (!isfinite(yawRate))
  {
    return yawRate;
  }
  if (LineLyapunov_HasOmegaRefEstimate())
  {
    exitWarmup = false;
  }
  return warmingUp ? fminf(FORK_MAX_YAW_RAD_S,
                           fmaxf(-FORK_MAX_YAW_RAD_S, yawRate)) : yawRate;
}
