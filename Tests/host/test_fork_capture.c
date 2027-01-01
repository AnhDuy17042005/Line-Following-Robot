/* Reuse the hardware stubs and actual controller/FSM from the existing suite.
 * Its unrelated tuning-specific checks are not executed by this focused test. */
#define main ExistingRobotSuiteMain
#include "test_robot.c"
#undef main

static void enter_test_fork(bool left)
{
  setup(); tick();
  process.cargoColor = left ? COLOR_SENSOR_RED : COLOR_SENSOR_BLUE;
  Robot_EnterPhase(RUN_TO_FORK);
  pattern(1,1,0,1,1); tick();
  assert(process.phase == FORK && sideSeen && acquiredTicks == 0U);
}

static void require_centred_line(void)
{
  for (unsigned left=0; left<2U; ++left)
  {
    enter_test_fork(left != 0U);
    /* Outer AND inner side sensors must not end the fork without T3. */
    if (left) pattern(0,0,0,0,1);
    else pattern(1,0,0,0,0);
    for (unsigned i=0;i<8U;++i) { tick(); assert(process.phase == FORK); }
    if (left) pattern(0,0,0,1,0);
    else pattern(0,1,0,0,0);
    for (unsigned i=0;i<8U;++i) { tick(); assert(process.phase == FORK); }
    /* T3 alone is insufficient while the opposite branch is visible. */
    if (left) pattern(0,1,1,0,0);
    else pattern(0,0,1,1,0);
    for (unsigned i=0;i<8U;++i)
    { tick(); assert(process.phase == FORK && acquiredTicks == 0U); }

    pattern(0,0,1,0,0);
    for (unsigned i=1;i<FORK_ACQUIRED_TICKS;++i)
    { tick(); assert(process.phase == FORK && acquiredTicks == i); }
    tick();
    assert(process.phase == RUN_TO_END && !stopped);
    assert(fabsf(lyap.refE2) < 1e-7f);
    /* After handoff, adjacent/centre eyes use the ordinary five-eye error,
     * with no 15 mm fork offset. Allow the unchanged distance gate to update. */
    if (left) pattern(0,0,1,1,0);
    else pattern(0,1,1,0,0);
    for (unsigned i=0;i<6U;++i) tick();
    assert(process.phase == RUN_TO_END);
    /* EMA approaches the 7.5 mm position after handoff, preserving branch direction. */
    assert((left ? lyap.refE2 > .004f : lyap.refE2 < -.004f) &&
           fabsf(lyap.refE2) < .0075f);
  }
}

static void interrupted_confirmation(void)
{
  for (unsigned left=0;left<2U;++left)
  {
    for (unsigned gap=0;gap<6U;++gap)
    {
      enter_test_fork(left != 0U);
      pattern(0,0,1,0,0);
      tick(); tick(); assert(acquiredTicks == 2U && process.phase == FORK);
      unsigned restarted = 0U;
      switch (gap)
      {
        case 0: /* Centre goes white while a side eye still sees line. */
          if (left) pattern(0,0,0,1,0);
          else pattern(0,1,0,0,0);
          tick(); break;
        case 1: /* One all-white frame must not bridge two T3 sequences. */
          pattern(0,0,0,0,0); tick();
          if (END_WHITE_CONFIRM_TICKS == 1U)
          {
            assert(process.whitePaused && stopped && acquiredTicks == 0U);
            continue; /* Paused at once; resume is covered by blue_run24_regression. */
          }
          assert(process.endWhiteTicks == 1U && !process.whitePaused);
          break;
        case 2: /* Opposite branch reappears. */
          if (left) pattern(0,1,1,0,0);
          else pattern(0,0,1,1,0);
          tick(); break;
        case 3:
          adcOk=false; tick(); adcOk=true; break;
        case 4:
          now+=20U; controlTicks+=2U; task_and_flush();
          restarted=1U; break; /* Current post-gap sample starts a new sequence. */
        default:
          measuredRight=NAN; tick(); measuredRight=60; break;
      }
      assert(process.phase == FORK && acquiredTicks == restarted);
      pattern(0,0,1,0,0);
      for (unsigned i=restarted+1U;i<=FORK_ACQUIRED_TICKS;++i)
      {
        tick();
        assert(process.phase == (i == FORK_ACQUIRED_TICKS ? RUN_TO_END : FORK));
      }
    }
  }
}

static void threshold_and_route_history(void)
{
  setup();
  float error; bool side, acquired, sample;
  ForkNavigation_Begin();
  pattern(0,0,1,0,0);
  for (unsigned i=0;i<5U;++i)
  {
    assert(ForkNavigation_Calculate(adc,false,&error,&side,&acquired,&sample));
    assert(acquired && !side);
    assert(!ForkNavigation_AdvanceAcquisition(side,acquired));
  }
  /* With known route history, test exact normalised threshold 0.35. */
  pattern(0,1,0,0,0);
  assert(ForkNavigation_Calculate(adc,false,&error,&side,&acquired,&sample));
  assert(!ForkNavigation_AdvanceAcquisition(side,acquired));
  adc[2]=1699;
  assert(ForkNavigation_Calculate(adc,false,&error,&side,&acquired,&sample));
  assert(!acquired && !ForkNavigation_AdvanceAcquisition(side,acquired));
  adc[2]=1700;
  for (unsigned i=0;i<FORK_ACQUIRED_TICKS;++i)
  {
    assert(ForkNavigation_Calculate(adc,false,&error,&side,&acquired,&sample));
    assert(acquired);
    assert(ForkNavigation_AdvanceAcquisition(side,acquired) ==
           (i+1U == FORK_ACQUIRED_TICKS));
  }
}

static void blue_run24_regression(void)
{
  setup(); tick();
  const uint16_t white[5]={188,190,189,211,208};
  const uint16_t black[5]={3664,3420,3399,3428,3603};
  assert(LineError_SetCalibration(white,black));
  process.cargoColor=COLOR_SENSOR_BLUE;
  Robot_EnterPhase(RUN_TO_FORK);
  const uint16_t samples[][5]={
    {1038,2962,319,224,3199},
    {3584,2902,197,247,1640},
    {3531,2248,193,230,258},
    {2913,224,201,255,264}
  };
  for (unsigned i=0;i<sizeof(samples)/sizeof(samples[0]);++i)
  {
    memcpy(adc,samples[i],sizeof(adc)); tick();
    assert(process.phase == FORK && acquiredTicks == 0U);
  }
  const uint16_t whiteSample[5]={192,255,203,180,255};
  memcpy(adc,whiteSample,sizeof(adc));
  for (unsigned i=1;i<END_WHITE_CONFIRM_TICKS;++i)
  { tick(); assert(!process.whitePaused && process.phase == FORK); }
  tick();
  assert(process.whitePaused && stopped && process.phase == FORK);
  /* Existing manual reposition recovery is preserved. */
  memcpy(adc,white,sizeof(adc)); adc[2]=black[2]; tick();
  assert(!process.whitePaused && !stopped && process.phase == RUN_TO_END);
}

int main(void)
{
  fork_inner_capture();
  require_centred_line();
  interrupted_confirmation();
  threshold_and_route_history();
  blue_run24_regression();
  puts("PASS: both forks require 3 consecutive T3 samples; inner/outer-only rejection; opposite-side clearance; ADC/tick/RPM/white interruptions; five-eye handoff; blue run24 regression; original white stop/recovery");
  return 0;
}
