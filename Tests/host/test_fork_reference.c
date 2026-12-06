/* Exercise the real FSM/controller using the established hardware stubs. */
#define main ExistingRobotSuiteMain
#include "test_robot.c"
#undef main

static void fixed_reference_and_live_estimator(void)
{
  for (int sign=-1; sign<=1; sign+=2)
  {
    LineLyapunov_Reset();
    const float fixed=sign*.525f;
    /* Deliberately feed curvature opposite to the requested branch. */
    const float measuredYaw=-sign*.30f;
    float left=(.35f-.5f*WHEEL_SPACING_M*measuredYaw)*60/(LYAP_PI*WHEEL_DIAMETER_M);
    float right=(.35f+.5f*WHEEL_SPACING_M*measuredYaw)*60/(LYAP_PI*WHEEL_DIAMETER_M);
    for (unsigned i=0;i<600U;++i)
    {
      assert(isfinite(LineLyapunov_UpdateWithFixedOmegaRef(0,.35f,left,right,.01f,fixed)));
      near(LineLyapunov_GetOmegaRef(),fixed,1e-6f);
    }
    assert(LineLyapunov_HasOmegaRefEstimate());
    near(LineLyapunov_GetE3(),asinf(LINE_SENSOR_D_M*measuredYaw/.35f),2e-5f);
    near(LineLyapunov_GetOmegaRefRaw(),measuredYaw,.002f);
    assert(lyap.omegaRefFiltered*fixed<0);
    /* Fixed mode obeys the same feasible e3* bounds and invalid-input reset. */
    LineLyapunov_UpdateWithFixedOmegaRef(0,.10f,0,0,.01f,sign*10.f);
    near(LineLyapunov_GetOmegaRef(),sign*.99f*.10f/LINE_SENSOR_D_M,1e-6f);
    assert(isnan(LineLyapunov_UpdateWithFixedOmegaRef(0,.35f,left,right,.01f,NAN)));
    near(LineLyapunov_GetE3(),0,0);
    near(LineLyapunov_GetOmegaRef(),0,0);
    assert(!LineLyapunov_HasOmegaRefEstimate());
  }
}

static void blue_log_wrong_direction_regression(void)
{
  const float errors[]={-.008044f,-.014795f};
  const float headings[]={-.073f,-.267f};
  const float references[]={.241f,-.025f};
  for (int mirror=0;mirror<2;++mirror)
  {
    float sign=mirror ? -1.f : 1.f;
    for (unsigned i=0;i<2U;++i)
    {
      LineLyapunov_Reset();
      lyap.initialized=true;
      lyap.e3=sign*headings[i]; lyap.sinE3=sinf(lyap.e3);
      lyap.omegaRefReady=true;
      lyap.omegaRefFiltered=sign*references[i];
      LyapState saved=lyap;
      float previous=LineLyapunov_UpdateWithInitialOmegaRef(
          sign*errors[i],.35f,0,0,.01f,-sign*.525f);
      assert(previous*sign>0); /* Old policy commanded the opposite direction. */
      lyap=saved;
      float corrected=ForkNavigation_UpdateYaw(
          sign*errors[i],true,mirror!=0,0,0,.01f);
      assert(corrected*sign < -1.0f);
      near(LineLyapunov_GetOmegaRef(),
           -sign*ROBOT_CRUISE_SPEED_MPS*FORK_INITIAL_CURVATURE_INV_M,1e-6f);
      near(LineLyapunov_GetE3(),saved.e3,0);
    }
  }
}

static void release_on_five_eye_handoff(void)
{
  for (unsigned left=0;left<2U;++left)
  {
    setup(); tick();
    process.cargoColor=left ? COLOR_SENSOR_RED : COLOR_SENSOR_BLUE;
    Robot_EnterPhase(RUN_TO_FORK);
    pattern(1,1,0,1,1); tick();
    assert(process.phase==FORK);
    const float fixed=(left ? 1.f : -1.f)*
                      ROBOT_CRUISE_SPEED_MPS*FORK_INITIAL_CURVATURE_INV_M;
    for (unsigned i=0;i<40U;++i)
    {
      tick(); assert(process.phase==FORK);
      near(LineLyapunov_GetOmegaRef(),fixed,1e-6f);
    }
    assert(LineLyapunov_HasOmegaRefEstimate());
    pattern(0,0,1,0,0);
    for (unsigned i=1;i<FORK_ACQUIRED_TICKS;++i)
    {
      tick(); assert(process.phase==FORK);
      /* T3-only synthetic samples still reset the estimator, as before. */
      assert(!LineLyapunov_HasOmegaRefEstimate());
    }
    tick(); assert(process.phase==RUN_TO_END && exitWarmup);
    near(LineLyapunov_GetE3(),0,0);
    near(LineLyapunov_GetOmegaRef(),fixed,1e-6f);
    for (unsigned i=0;i<120U;++i) tick();
    assert(process.phase==RUN_TO_END && !exitWarmup && !stopped);
    assert(fabsf(LineLyapunov_GetOmegaRef()) < fabsf(fixed)*.5f);
  }
}

int main(void)
{
  fixed_reference_and_live_estimator();
  blue_log_wrong_direction_regression();
  release_on_five_eye_handoff();
  puts("PASS: fixed fork reference despite opposite estimated curvature; live e3/curvature estimators; blue-log/mirrored regressions; equilibrium clamp/reset; release after stable T3 and five-eye warmup");
  return 0;
}
