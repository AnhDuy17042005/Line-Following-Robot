#include "robot_internal.h"

typedef struct
{
  float kp;             // Proportional gain: convert current RPM error into duty.
  float ki;             // Integral gain: convert accumulated error into duty.
  float integral;       // Accepted error-time integral [RPM.s].
} SpeedPiState;

/* Each wheel has its own gains and integral history; state is not shared. */
static SpeedPiState leftPi = {0.72892f, 6.3088f, 0.0f};
static SpeedPiState rightPi = {0.73493f, 6.5438f, 0.0f};

/* ----- RPM error -> candidate integral -> anti-windup -> 0..100% duty -----
 * setRpm: target speed; measuredRpm: encoder speed; periodSeconds: cycle duration [s].
 * This function calculates duty only; Motor_SetDuty writes PWM to the driver.
 */
static float SpeedPi_Step(SpeedPiState *state, float setRpm,
                          float measuredRpm, float periodSeconds)
{
  /* ----- 1. No forward request: clear the integral and return zero duty ----- */
  if (setRpm <= 0.0f)
  {
    state->integral = 0.0f;
    return 0.0f;
  }

  /* ----- 2. Speed error: positive when too slow, negative when too fast ----- */
  float error = setRpm - measuredRpm;

  /* ----- 3. Calculate a candidate integral and duty without committing state ----- */
  float nextIntegral = state->integral + error * periodSeconds;
  float nextDuty = state->kp * error + state->ki * nextIntegral;

  /* ----- 4. Prevent windup by accepting integration only when appropriate ----- */
  if (!((nextDuty > 100.0f && error > 0.0f) ||
        (nextDuty < 0.0f && error < 0.0f)))
  {
    state->integral = nextIntegral;
  }

  /* ----- 5. Calculate duty using the accepted integral, which may still be the old value ----- */
  float duty = state->kp * error + state->ki * state->integral;

  /* ----- 6. Clamp applied duty to 0..100%; this function does not command reverse ----- */
  if (duty < 0.0f)
  {
    return 0.0f;
  }
  if (duty > 100.0f)
  {
    return 100.0f;
  }
  return duty;
}

/* Clear both wheels' integral histories; this function alone does not stop PWM. */
void SpeedPi_Reset(void)
{
  leftPi.integral = 0.0f;
  rightPi.integral = 0.0f;
}

/* ----- Apply the same algorithm to both wheels using separate PI states ----- */
void SpeedPi_Update(float leftSetRpm, float rightSetRpm,
                    float leftMeasuredRpm, float rightMeasuredRpm,
                    float periodSeconds, float *leftDutyPercent,
                    float *rightDutyPercent)
{
  *leftDutyPercent = SpeedPi_Step(&leftPi, leftSetRpm,
                                  leftMeasuredRpm, periodSeconds);
  *rightDutyPercent = SpeedPi_Step(&rightPi, rightSetRpm,
                                   rightMeasuredRpm, periodSeconds);
}
