#include "robot_internal.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

static float rpm(float speed)
{
  return speed * 60.0f / (3.14159265f * WHEEL_DIAMETER_M);
}

static void near(float actual, float expected, float tolerance)
{
  assert(isfinite(actual));
  assert(fabsf(actual - expected) <= tolerance);
}

/* Constant-curvature motion from Section 6.2: e2=0 and sin(e3)=d*w/v.
   Measured wheel speeds are supplied independently of the control output. */
static void curve(float speed, float yaw)
{
  const int ticksPerSample = (int)ceilf(.012f / (speed * .01f));
  float left = rpm(speed - WHEEL_SPACING_M * yaw / 2.0f);
  float right = rpm(speed + WHEEL_SPACING_M * yaw / 2.0f);
  LineLyapunov_Reset();
  near(LineLyapunov_Update(0, speed, left, right, .01f), 0, 1e-6f);
  for (int tick = 1; tick <= 500; ++tick)
  {
    float command = LineLyapunov_Update(0, speed, left, right, .01f);
    if (tick < ticksPerSample)
      near(LineLyapunov_GetE3(), 0, 1e-6f);
    else
      near(LineLyapunov_GetE3(), asinf(LINE_SENSOR_D_M * yaw / speed), 2e-5f);
    if (tick < 9 * ticksPerSample) /* N + 1 distance-gated phi samples. */
    {
      near(LineLyapunov_GetOmegaRefRaw(), 0, 1e-6f);
      near(LineLyapunov_GetOmegaRef(), 0, 1e-6f);
    }
    else
    {
      near(LineLyapunov_GetOmegaRefRaw(), yaw, 2e-4f);
      /* With no extra low-pass stage, the first complete window is usable. */
      near(LineLyapunov_GetOmegaRef(), yaw, 2e-4f);
      if (tick >= 480)
      {
        near(LineLyapunov_GetOmegaRef(), yaw, .002f);
        near(command, yaw, .003f);
      }
    }
  }
  LineLyapunov_Reset();
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRef(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_Update(0, speed, left, right, .01f), 0, 0);
}

static void curvature_limits(void)
{
  const float speed = .25f, yaw = 1.5f;
  float left = rpm(speed - WHEEL_SPACING_M * yaw / 2);
  float right = rpm(speed + WHEEL_SPACING_M * yaw / 2);
  LineLyapunov_Reset();
  for (int i=0; i<400; ++i)
    assert(isfinite(LineLyapunov_Update(0, speed, left, right, .01f)));
  near(LineLyapunov_GetOmegaRefRaw(), yaw, .001f);
  near(LineLyapunov_GetOmegaRef(), .99f * speed / LINE_SENSOR_D_M, .001f);
  /* Apply the lower reference-speed bound immediately, even between updates. */
  LineLyapunov_Update(0, .10f, 0, 0, .01f);
  near(LineLyapunov_GetOmegaRef(), .99f * .10f / LINE_SENSOR_D_M, .001f);

  LineLyapunov_Reset();
  float rawPeak=0;
  for (int i=0; i<400; ++i)
  {
    /* Alternating 7.5 mm centroid steps on a straight line. */
    float error = ((i/11)%2) ? .0075f : -.0075f;
    assert(isfinite(LineLyapunov_Update(error, speed, rpm(speed), rpm(speed), .01f)));
    rawPeak=fmaxf(rawPeak, fabsf(LineLyapunov_GetOmegaRefRaw()));
    float raw = LineLyapunov_GetOmegaRefRaw();
    float maxRef = .99f * speed / LINE_SENSOR_D_M;
    near(LineLyapunov_GetOmegaRef(), fminf(maxRef, fmaxf(-maxRef, raw)), 2e-6f);
  }
  assert(rawPeak > .05f);
  LineLyapunov_Reset();
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(), 0, 0);
}

static void initial_curvature(void)
{
  const float speed = .25f;
  for (int sign = -1; sign <= 1; sign += 2)
  {
    LineLyapunov_Reset();
    float initialOmegaRef = sign * .30f;
    float measuredOmegaRef = sign * .18f;
    float leftRpm = rpm(speed - WHEEL_SPACING_M * measuredOmegaRef / 2);
    float rightRpm = rpm(speed + WHEEL_SPACING_M * measuredOmegaRef / 2);
    for (int tick = 0; tick < 40; ++tick)
    {
      float command = LineLyapunov_UpdateWithInitialOmegaRef(
          0, speed, leftRpm, rightRpm, .01f, initialOmegaRef);
      assert(isfinite(command));
      assert(!LineLyapunov_HasOmegaRefEstimate());
      near(LineLyapunov_GetOmegaRefRaw(), 0, 1e-6f);
      near(LineLyapunov_GetOmegaRef(), initialOmegaRef, 1e-6f);
    }
    for (int tick = 0; tick < 80; ++tick)
      assert(isfinite(LineLyapunov_UpdateWithInitialOmegaRef(
          0, speed, leftRpm, rightRpm, .01f, initialOmegaRef)));
    near(LineLyapunov_GetOmegaRefRaw(), measuredOmegaRef, 2e-4f);
    near(LineLyapunov_GetOmegaRef(), measuredOmegaRef, 2e-4f);
    assert(LineLyapunov_HasOmegaRefEstimate());
    LineLyapunov_Reset();
    near(LineLyapunov_GetOmegaRef(), 0, 0);
    assert(!LineLyapunov_HasOmegaRefEstimate());
    assert(isnan(LineLyapunov_UpdateWithInitialOmegaRef(
        0, speed, leftRpm, rightRpm, .01f, NAN)));
    near(LineLyapunov_GetOmegaRef(), 0, 0);
  }
}

int main(void)
{
  LineLyapunov_Reset();
  for (int i = 0; i < 100; ++i)
    near(LineLyapunov_Update(0, .25f, rpm(.25f), rpm(.25f), .01f), 0, 1e-6f);

  for (int sign = -1; sign <= 1; sign += 2)
  {
    LineLyapunov_Reset();
    float error = sign * .005f;
    near(LineLyapunov_Update(error, .25f, 0, 0, .01f),
         1.13f * 1.13f / .25f * error, 1e-5f);
    near(LineLyapunov_Update(error, .35f, 0, 0, .01f),
         1.13f * 1.13f / .35f * error, 1e-5f);
    /* Speed changes recompute gains without fabricating measured distance. */
    near(LineLyapunov_Update(error, .10f, 0, 0, .01f),
         .452f * .452f / .10f * error, 1e-5f);
    near(LineLyapunov_Update(error, 0, 0, 0, .01f),
         .226f * .226f / .05f * error, 1e-5f);
    near(LineLyapunov_Update(sign, .25f, 0, 0, .01f), sign * 4.0f, 0);
    near(LineLyapunov_GetE3(), 0, 0);
    near(LineLyapunov_GetOmegaRef(), 0, 0);
    near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
    curve(.25f, sign * .25f / .8f); /* R800 */
    curve(.25f, sign * .25f / .5f);
    curve(.35f, sign * .35f / .8f);
    curve(.35f, sign * .35f / .5f); /* R500 and reset/curved reentry */

    LineLyapunov_Reset();
    LineLyapunov_Update(0, .25f, rpm(.25f), rpm(.25f), .01f);
    for (int i = 1; i <= 5; ++i)
      LineLyapunov_Update(sign * .1f, .25f, rpm(.25f), rpm(.25f), .01f);
    near(LineLyapunov_GetE3(), sign * asinf(1), 1e-6f); /* asin clamp */
  }

  /* Every argument rejects NaN/Inf; a bad call clears accumulated history. */
  const float invalid[] = {NAN, INFINITY, -INFINITY};
  for (unsigned bad = 0; bad < sizeof(invalid) / sizeof(invalid[0]); ++bad)
    for (int arg = 0; arg < 5; ++arg)
    {
      float input[] = {.001f, .25f, 60, 65, .01f};
      input[arg] = invalid[bad];
      assert(isnan(LineLyapunov_Update(input[0], input[1], input[2], input[3], input[4])));
      near(LineLyapunov_GetE3(), 0, 0);
      near(LineLyapunov_GetOmegaRef(), 0, 0);
      near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
    }
  assert(isnan(LineLyapunov_Update(0, .25f, 0, 0, 0)));
  assert(isnan(LineLyapunov_Update(0, .25f, 0, 0, -.01f)));
  assert(isnan(LineLyapunov_Update(0, -.25f, 0, 0, .01f)));
  assert(isnan(LineLyapunov_Update(FLT_MAX, .25f, 0, 0, .01f)));
  assert(isnan(LineLyapunov_Update(0, .25f, FLT_MAX, FLT_MAX, FLT_MAX)));
  near(LineLyapunov_Update(0, .25f, rpm(.25f), rpm(.25f), .01f), 0, 0);
  curvature_limits();
  initial_curvature();
  puts("PASS: N=8 curvature window, initial fork reference, equilibrium bounds, Lyapunov law, signs, measured-distance gate, R500/R800 reentry, speed changes, clamps and invalid-input resets");
}
