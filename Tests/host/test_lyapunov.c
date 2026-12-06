#include "robot_internal.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
/* Dùng cùng tham số tuning với firmware, kiểm tra đáp ứng bằng công thức độc lập. */
#include "../../Core/Robot/lyapunov.c"

static float rpm(float speed)
{
  return speed * 60.0f / (3.14159265f * WHEEL_DIAMETER_M);
}

static void near(float actual, float expected, float tolerance)
{
  assert(isfinite(actual));
  assert(fabsf(actual - expected) <= tolerance);
}

/* Chuyển động với curvature không đổi theo Mục 6.2: e2=0 và sin(e3)=d*w/v.
   Vận tốc bánh xe đo được được cung cấp độc lập với output của controller. */
static void curve(float speed, float yaw, float period)
{
  const int ticksPerSample = (int)ceilf(LYAP_DS_MIN_M / (speed * period));
  /* Sai số trừ hai góc/thời điểm float tăng khi rút ngắn cửa sổ đạo hàm. */
  const float rawTolerance = 2e-4f * fmaxf(1.0f, 8.0f / LYAP_WR_WINDOW);
  float left = rpm(speed - WHEEL_SPACING_M * yaw / 2.0f);
  float right = rpm(speed + WHEEL_SPACING_M * yaw / 2.0f);
  LineLyapunov_Reset();
  near(LineLyapunov_Update(0, speed, left, right, period), 0, 1e-6f);
  for (int tick = 1; tick <= 1400; ++tick)
  {
    float command = LineLyapunov_Update(0, speed, left, right, period);
    if (tick < ticksPerSample)
      near(LineLyapunov_GetE3(), 0, 1e-6f);
    else
      near(LineLyapunov_GetE3(), asinf(LINE_SENSOR_D_M * yaw / speed), 2e-5f);
    if (tick < (int)(LYAP_WR_WINDOW + 1U) * ticksPerSample)
    {
      near(LineLyapunov_GetOmegaRefRaw(), 0, 1e-6f);
      near(LineLyapunov_GetOmegaRef(), 0, 1e-6f);
    }
    else
    {
      near(LineLyapunov_GetOmegaRefRaw(), yaw, rawTolerance);
      /* Step response giải tích: cập nhật một lần với Ts/tau cho mỗi mẫu phi mới.
         Giá trị phải được giữ nguyên tại mọi tick giữa các mẫu. */
      int updates = tick / ticksPerSample - (int)LYAP_WR_WINDOW;
      float expected = yaw * (1.0f - powf(1.0f - period / LYAP_WR_FILTER_TAU_S, updates));
      near(LineLyapunov_GetOmegaRef(), expected, 2e-4f);
      if (tick >= 1380)
      {
        near(LineLyapunov_GetOmegaRef(), yaw, .002f);
        near(command, yaw, .003f);
      }
    }
  }
  float held = LineLyapunov_GetOmegaRef();
  float heldRaw = LineLyapunov_GetOmegaRefRaw();
  /* Chưa di chuyển: cả cửa sổ lẫn bộ lọc đều không được cập nhật. */
  for (int tick = 0; tick < 100; ++tick)
  {
    assert(isfinite(LineLyapunov_Update(0, speed, 0, 0, period)));
    near(LineLyapunov_GetOmegaRef(), held, 0);
    near(LineLyapunov_GetOmegaRefRaw(), heldRaw, 0);
  }
  /* Input không hợp lệ cũng phải xóa lịch sử low-pass khác 0. */
  assert(isnan(LineLyapunov_Update(0, speed, NAN, 0, period)));
  near(LineLyapunov_Update(0, speed, left, right, period), 0, 0);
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
  for (int i=0; i<600; ++i)
    assert(isfinite(LineLyapunov_Update(0, speed, left, right, .01f)));
  near(LineLyapunov_GetOmegaRefRaw(), yaw, .001f);
  near(LineLyapunov_GetOmegaRef(), .99f * speed / LINE_SENSOR_D_M, .001f);
  /* Áp dụng ngay giới hạn dưới của vận tốc reference, kể cả giữa các lần cập nhật. */
  LineLyapunov_Update(0, .10f, 0, 0, .01f);
  near(LineLyapunov_GetOmegaRef(), .99f * .10f / LINE_SENSOR_D_M, .001f);
  LineLyapunov_Update(0, speed, 0, 0, .01f);
  near(LineLyapunov_GetOmegaRef(), .99f * speed / LINE_SENSOR_D_M, .001f);

  LineLyapunov_Reset();
  float rawPeak=0, filteredPeak=0, expected=0;
  const int ticksPerSample = (int)ceilf(LYAP_DS_MIN_M / (speed * .01f));
  const int firstEstimateTick = (int)(LYAP_WR_WINDOW + 1U) * ticksPerSample;
  for (int i=0; i<400; ++i)
  {
    /* Centroid thay đổi luân phiên từng bước 7.5 mm trên line thẳng. */
    float error = ((i/11)%2) ? .0075f : -.0075f;
    assert(isfinite(LineLyapunov_Update(error, speed, rpm(speed), rpm(speed), .01f)));
    rawPeak=fmaxf(rawPeak, fabsf(LineLyapunov_GetOmegaRefRaw()));
    float raw = LineLyapunov_GetOmegaRefRaw();
    if (i >= firstEstimateTick && i % ticksPerSample == 0)
      expected += (.01f / LYAP_WR_FILTER_TAU_S) * (raw - expected);
    float maxRef = .99f * speed / LINE_SENSOR_D_M;
    near(LineLyapunov_GetOmegaRef(), fminf(maxRef, fmaxf(-maxRef, expected)), 2e-6f);
    filteredPeak = fmaxf(filteredPeak, fabsf(LineLyapunov_GetOmegaRef()));
  }
  assert(rawPeak > .05f);
  assert(filteredPeak < rawPeak * .5f);
  LineLyapunov_Reset();
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(), 0, 0);
}

static void initial_curvature(void)
{
  const float speed = .25f;
  const int ticksPerSample = (int)ceilf(LYAP_DS_MIN_M / (speed * .01f));
  const int firstEstimateTick = (int)(LYAP_WR_WINDOW + 1U) * ticksPerSample;
  for (int sign = -1; sign <= 1; sign += 2)
  {
    LineLyapunov_Reset();
    float initialOmegaRef = sign * .30f;
    float measuredOmegaRef = sign * .18f;
    float leftRpm = rpm(speed - WHEEL_SPACING_M * measuredOmegaRef / 2);
    float rightRpm = rpm(speed + WHEEL_SPACING_M * measuredOmegaRef / 2);
    for (int tick = 0; tick < 1500; ++tick)
    {
      float command = LineLyapunov_UpdateWithInitialOmegaRef(
          0, speed, leftRpm, rightRpm, .01f,
          tick < 70 ? initialOmegaRef : 0.0f);
      assert(isfinite(command));
      if (tick < firstEstimateTick)
      {
        assert(!LineLyapunov_HasOmegaRefEstimate());
        near(LineLyapunov_GetOmegaRefRaw(), 0, 1e-6f);
        near(LineLyapunov_GetOmegaRef(), initialOmegaRef, 1e-6f);
      }
      else
      {
        assert(LineLyapunov_HasOmegaRefEstimate());
        int updates = tick / ticksPerSample - (int)LYAP_WR_WINDOW;
        float expected = measuredOmegaRef + (initialOmegaRef - measuredOmegaRef) *
                         powf(1.0f - .01f / LYAP_WR_FILTER_TAU_S, updates);
        near(LineLyapunov_GetOmegaRef(), expected, 2e-4f);
      }
    }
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
  /* Dùng Tp và zeta hiện tại để kiểm tra gain theo Mục 6.2.5. */
  const float expectedWn = LYAP_PI /
      (LYAP_TP_S * sqrtf(1.0f - LYAP_ZETA * LYAP_ZETA));
  LineLyapunov_Reset();
  for (int i = 0; i < 100; ++i)
    near(LineLyapunov_Update(0, .25f, rpm(.25f), rpm(.25f), .01f), 0, 1e-6f);

  for (int sign = -1; sign <= 1; sign += 2)
  {
    LineLyapunov_Reset();
    float error = sign * .005f;
    near(LineLyapunov_Update(error, .25f, 0, 0, .01f),
         expectedWn * expectedWn / .25f * error, 1e-5f);
    near(LineLyapunov_Update(error, .35f, 0, 0, .01f),
         expectedWn * expectedWn / .35f * error, 1e-5f);
    /* Thay đổi vận tốc sẽ tính lại gain mà không tạo thêm quãng đường đo giả. */
    near(LineLyapunov_Update(error, .10f, 0, 0, .01f),
         expectedWn * expectedWn / .10f * error, 1e-5f);
    near(LineLyapunov_Update(error, 0, 0, 0, .01f),
         expectedWn * expectedWn / .05f * error, 1e-5f);
    near(LineLyapunov_Update(sign, .25f, 0, 0, .01f), sign * 4.0f, 0);
    near(LineLyapunov_GetE3(), 0, 0);
    near(LineLyapunov_GetOmegaRef(), 0, 0);
    near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
    curve(.25f, sign * .25f / .8f, .01f); /* R800 */
    curve(.25f, sign * .25f / .5f, .01f);
    curve(.35f, sign * .35f / .8f, .01f);
    curve(.35f, sign * .35f / .5f, .01f); /* R500 và reset/vào lại đoạn cong */
    curve(.25f, sign * .25f / .8f, .02f); /* Bộ lọc dùng Ts được truyền vào. */

    LineLyapunov_Reset();
    LineLyapunov_Update(0, .25f, rpm(.25f), rpm(.25f), .01f);
    for (int i = 1; i <= 5; ++i)
      LineLyapunov_Update(sign * .1f, .25f, rpm(.25f), rpm(.25f), .01f);
    near(LineLyapunov_GetE3(), sign * asinf(1), 1e-6f); /* giới hạn asin */
  }

  /* Mọi đối số đều từ chối NaN/Inf; lời gọi không hợp lệ xóa lịch sử tích lũy. */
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
  printf("PASS: N=%u window, step response, sample holds, noise attenuation, fork reference blending, equilibrium bounds, Lyapunov law, signs, measured-distance gate, R500/R800 reentry, speed changes, clamps and invalid-input resets\n", (unsigned)LYAP_WR_WINDOW);
}
