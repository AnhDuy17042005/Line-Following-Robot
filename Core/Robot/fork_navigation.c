#include "robot_internal.h"

#include <math.h>
#include <stddef.h>

#define FORK_PATTERN_TICKS 1U                   // One matching pattern is sufficient to confirm a fork.
#define FORK_SPEED_MPS ROBOT_CRUISE_SPEED_MPS
#define FORK_MAX_YAW_RAD_S 2.0f

/* Curvature = 2.0 /m: reference 0.70 rad/s */
#define FORK_INITIAL_CURVATURE_INV_M 2.0f
#define FORK_ACQUIRED_TICKS 3U                  // Require 3 consecutive branch-acquisition matches; nominal cycle is 10 ms.

#define FORK_SIDE_SIGNAL 0.35f
#define FORK_CENTER_WHITE_MAX 0.20f
#define FORK_BRANCH_CENTER_SIGNAL 0.35f
#define FORK_OPPOSITE_WHITE_MAX 0.20f

static uint8_t patternTicks;
static uint8_t acquiredTicks;
static bool sideSeen;                           // Remember whether the selected side has seen line during this turn.
static bool exitWarmup;                         // Transitioning from branch tracking to estimation with all five sensors.

void ForkNavigation_Reset(void)
{
  patternTicks = 0U;
  acquiredTicks = 0U;
  sideSeen = false;
  exitWarmup = false;
}

/* ----- 1. Detect a fork: at least one black sensor on each side, with T3 white ----- */
bool ForkNavigation_PatternConfirmed(
    const uint16_t values[LINE_SENSOR_COUNT])
{
  float signal[LINE_SENSOR_COUNT];

  if (!LineError_GetSignals(values, signal))
  {
    patternTicks = 0U;
    return false;
  }

  float right = fmaxf(signal[0], signal[1]);    // Take the stronger reading from right-side T1/T2.
  float left  = fmaxf(signal[3], signal[4]);     // Take the stronger reading from left-side T4/T5.

  /* Recognize a fork only when both sides see black and T3 sees white. */
  if (left >= FORK_SIDE_SIGNAL &&
      right >= FORK_SIDE_SIGNAL &&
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

/* Begin a turn: clear branch-capture history and transition flags. */
void ForkNavigation_Begin(void)
{
  acquiredTicks = 0U;
  sideSeen = false;
  exitWarmup = false;
}

/* Missing/late samples break the streak; never join separated confirmations. */
void ForkNavigation_InvalidateSample(void)
{
  patternTicks = 0U;
  acquiredTicks = 0U;
}

/* ----- 2. Track the selected branch: choose a sensor pair, calculate error, and check T3 -----
 * turnLeft=true uses T4/T5; false uses T1/T2.
 */
bool ForkNavigation_Calculate(
    const uint16_t values[LINE_SENSOR_COUNT],
    bool turnLeft,
    float *errorMeters,
    bool *selectedSideSeen,
    bool *branchAcquired,
    bool *estimatorSampleValid)
{
  if (estimatorSampleValid == NULL)
  {
    return false;
  }

  *estimatorSampleValid = false;

  if (errorMeters == NULL ||
      selectedSideSeen == NULL ||
      branchAcquired == NULL)
  {
    return false;
  }

  float signal[LINE_SENSOR_COUNT];

  if (!LineError_GetSignals(values, signal))
  {
    return false;
  }

  /* ----- Calculate position using only the selected branch's sensor pair ----- */
  uint32_t innerIndex = turnLeft ? 3U : 1U;     // Inner sensor: T4 for left, T2 for right.
  uint32_t outerIndex = turnLeft ? 4U : 0U;     // Outer sensor: T5 for left, T1 for right.

  float selectedInner = signal[innerIndex];
  float selectedOuter = signal[outerIndex];

  float oppositeInner = signal[turnLeft ? 1U : 3U];
  float oppositeOuter = signal[turnLeft ? 0U : 4U];

  /* ----- Do the measured signals show line on the left side? ----- */
  *selectedSideSeen =
      selectedInner >= 0.25f ||
      selectedOuter >= 0.25f;

  /* ----- Handoff: T3 >= 0.35 and both opposite-side sensors < 0.20 ----- */
  bool centerSeen =
      signal[2] >= FORK_BRANCH_CENTER_SIGNAL;

  bool oppositeClear =
      oppositeInner < FORK_OPPOSITE_WHITE_MAX &&
      oppositeOuter < FORK_OPPOSITE_WHITE_MAX;

  /*
   * During a turn, only the two sensors on the selected side steer the robot.
   * The inner sensor defines zero error.
   * The outer sensor steers the robot farther into the selected branch.
   */
  bool selectedLineValid = LineError_CalculateRange(
      values,
      turnLeft ? 3U : 0U,
      turnLeft ? 4U : 1U,
      errorMeters);

  /* ----- Do the measured signals show centered line and a clear right side? ----- */
  *branchAcquired = oppositeClear && centerSeen;

  if (selectedLineValid)
  {
    // Shift zero to the inner sensor: subtract 15 mm for left, add 15 mm for right.
    *errorMeters -= turnLeft ? 0.015f : -0.015f;
    *estimatorSampleValid = true;               // Real measured error, suitable for estimator updates.
    return true;
  }

  /*
   * Line may move from the side pair to T3 before
   * confirmation completes. T3 is used only for handoff;
   * opposite-side sensors do not participate in steering.
   */
  if (centerSeen && oppositeClear)
  {
    *errorMeters = 0.0f;                        // Synthetic zero while awaiting confirmation, rather than e2 measured from the pair.
    return true;
  }

  return false;
}

/* ----- 3. Finish capture after seeing the selected side and 3 consecutive T3/opposite matches ----- */
bool ForkNavigation_AdvanceAcquisition(
    bool selectedSideSeen,
    bool branchAcquired)
{
  if (selectedSideSeen)
  {
    sideSeen = true;                            // Keep this flag even after line moves from the side pair into T3.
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
    acquiredTicks = 0U;                         // An interrupted condition restarts the streak from zero.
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

static float ForkNavigation_InitialOmegaRef(
    bool turnLeft,
    float speedMps)
{
  // Positive reference for left, negative for right; magnitude = forward speed x reference curvature.
  return (turnLeft ? 1.0f : -1.0f) *
         speedMps *
         FORK_INITIAL_CURVATURE_INV_M;
}

/* ----- 4. FORK: Lyapunov with a fixed omega_R reference in the selected direction ----- */
float ForkNavigation_UpdateYaw(
    float errorMeters,
    bool estimatorSampleValid,
    bool turnLeft,
    float leftRpm,
    float rightRpm,
    float periodSeconds)
{
  if (!estimatorSampleValid)
  {
    /*
     * A handoff based on T3 alone supplies a synthetic sample,
     * rather than a measured lateral error.
     */
    LineLyapunov_Reset();                       // Do not feed synthetic T3 e2 samples into the estimator.
    return 0.0f;                                // Temporarily request zero yaw; orchestration still supplies forward speed.
  }

  /* Hold the reference only in FORK; T3 handoff and five-sensor warmup below
     still use normal estimation. Do not force the sign of the Lyapunov output. */
  float yawRate = (
      LineLyapunov_UpdateWithFixedOmegaRef)(
      errorMeters,
      FORK_SPEED_MPS,
      leftRpm,
      rightRpm,
      periodSeconds,
      ForkNavigation_InitialOmegaRef(turnLeft, FORK_SPEED_MPS));

  if (!isfinite(yawRate))
  {
    return yawRate;
  }

  return fminf(
      FORK_MAX_YAW_RAD_S,
      fmaxf(-FORK_MAX_YAW_RAD_S, yawRate));
}

/* ----- 5. After capture: use five-sensor e2, retaining the initial reference until estimates exist ----- */
float ForkNavigation_UpdateExitYaw(
    float errorMeters,
    bool turnLeft,
    float speedMps,
    float leftRpm,
    float rightRpm,
    float periodSeconds)
{
  bool warmingUp = exitWarmup;

  float yawRate = warmingUp
      ? LineLyapunov_UpdateWithInitialOmegaRef(
            errorMeters,
            speedMps,
            leftRpm,
            rightRpm,
            periodSeconds,
            ForkNavigation_InitialOmegaRef(turnLeft, speedMps))
      : LineLyapunov_Update(
            errorMeters,
            speedMps,
            leftRpm,
            rightRpm,
            periodSeconds);

  if (!isfinite(yawRate))
  {
    return yawRate;
  }

  if (LineLyapunov_HasOmegaRefEstimate())
  {
    exitWarmup = false;                         // Use normal control/estimation from the next update onward.
  }

  return warmingUp
      ? fminf(
            FORK_MAX_YAW_RAD_S,
            fmaxf(-FORK_MAX_YAW_RAD_S, yawRate))
      : yawRate;
}
