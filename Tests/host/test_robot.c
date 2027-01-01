/* Include the actual orchestration to test FSM boundaries without adding
   test hooks to firmware. Stub only hardware I/O; use actual line/control
   calculations. Record PI inputs while still executing the actual PI implementation. */
#include <assert.h>
#include <float.h>
#include <stdlib.h>
#include "robot_internal.h"
#include "../../Core/Robot/lyapunov.c"
#include "../../Core/Robot/fork_navigation.c"
#define SpeedPi_Update RealSpeedPi_Update
#define SpeedPi_Reset RealSpeedPi_Reset
#include "../../Core/Robot/pi_controller.c"
#undef SpeedPi_Update
#undef SpeedPi_Reset
#include "../../Core/Robot/main.c"

TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart3;
static uint32_t now;
static uint16_t adc[5];
static bool adcOk, stopped, invalidPi;
static float distance, measuredLeft, measuredRight, setLeft, setRight;
static unsigned piCalls, piResets, motorCalls, txLength, txCount;
static unsigned stopCalls, colorReads;
static float driveLeft, driveRight, lastPiPeriod;
static ColorSensorColor sampleColor;
static ColorSensorSample sampleData;
static ColorSensorStatus colorReadResult;
static char tx[256];
static char lastControlFrame[176];
static char wireLine[256];
static unsigned wireUsed;
static unsigned maxRuntimeChunk;
static char lastWarning[80];
static unsigned phaseFrames[8];
static bool delayColorInit;
static ColorSensorStatus colorInitResult;
static unsigned colorInitCalls;

uint32_t HAL_GetTick(void) { return now; }
static void capture_uart_line(void)
{
  memcpy(tx, wireLine, wireUsed); tx[wireUsed] = '\0';
  txLength = wireUsed; ++txCount;
  if (strncmp(tx, "WARN ", 5) == 0)
  {
    assert(wireUsed < sizeof(lastWarning));
    memcpy(lastWarning, tx, wireUsed + 1U);
  }
  unsigned long timestamp;
  if (strstr(tx, "|||") != NULL && sscanf(tx, "%lu", &timestamp) == 1)
  {
    char state[16];
    const char *separator = strstr(strstr(tx, "|||") + 3, "|||");
    assert(separator && sscanf(separator + 3, "%15s", state) == 1);
    unsigned phase = (unsigned)process.phase;
    for (unsigned candidate=RUN_TO_LOAD; candidate<=RUN_TO_END; ++candidate)
      if (strcmp(state, Robot_PhaseName((RobotPhase)candidate)) == 0) phase=candidate;
    assert(phase <= RUN_TO_END && wireUsed < sizeof(lastControlFrame));
    ++phaseFrames[phase];
    memcpy(lastControlFrame, tx, wireUsed + 1U);
  }
  wireUsed=0U;
}
int HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *s, uint16_t n, uint32_t t)
{
  (void)h; (void)t;
  if (bufferedUart)
  {
    assert(n <= UART_TX_CHUNK_SIZE);
    if (n > maxRuntimeChunk) maxRuntimeChunk=n;
  }
  for (uint16_t index=0U; index<n; ++index)
  {
    assert(wireUsed + 1U < sizeof(wireLine));
    wireLine[wireUsed++] = (char)s[index];
    if (s[index] == '\n') capture_uart_line();
  }
  return HAL_OK;
}
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
void HAL_GPIO_WritePin(int p, int n, int v) { (void)p; (void)n; (void)v; }
void HAL_GPIO_TogglePin(int p, int n) { (void)p; (void)n; }
bool Calibration_Init(void) { return true; }
uint32_t Calibration_GetBootResetFlags(void) { return 0; }
CalibrationStatus Calibration_Task(void) { return CALIBRATION_SAVED; }
bool LineSensor_Init(void) { return true; }
bool LineSensor_Read(uint16_t v[LINE_SENSOR_COUNT])
{ memcpy(v, adc, sizeof(adc)); return adcOk; }
bool LineSensor_ReadWithSums(uint16_t v[LINE_SENSOR_COUNT],
                             uint32_t sums[LINE_SENSOR_COUNT])
{
  if (!LineSensor_Read(v)) return false;
  for (uint32_t i=0U; i<LINE_SENSOR_COUNT; ++i) sums[i]=(uint32_t)v[i]*LINE_ADC_OVERSAMPLE;
  return true;
}
bool Motor_Init(void) { stopped = true; driveLeft = driveRight = 0; return true; }
void Motor_Stop(void) { stopped = true; ++stopCalls; driveLeft = driveRight = 0; }
void Motor_ResetDistance(void) { distance = 0; }
float Motor_GetDistanceMm(void) { return distance; }
void Motor_ReadSpeed(float dt, float *l, float *r)
{
  assert(dt > 0 && isfinite(dt)); *l = measuredLeft; *r = measuredRight;
}
void Motor_SetDuty(float l, float r)
{
  assert(isfinite(l) && l >= 0 && l <= 100);
  assert(isfinite(r) && r >= 0 && r <= 100);
  stopped = false; ++motorCalls; driveLeft = l; driveRight = r;
}
void Motor_GetTravelCounts(int32_t *l, int32_t *r) { *l = 100; *r = 100; }
void Motor_GetDriveState(uint32_t *l, uint32_t *r, bool *s)
{ *l = (uint32_t)lroundf(driveLeft); *r = (uint32_t)lroundf(driveRight); *s = !stopped; }
ColorSensorStatus ColorSensor_Init(uint8_t *id)
{
  (void)id;
  ++colorInitCalls;
  if (delayColorInit)
  {
    now += 113U; /* Actual initialization waits 3 + 110 ms. */
    controlTicks += 11U;
  }
  return colorInitResult;
}
ColorSensorStatus ColorSensor_Read(ColorSensorSample *s)
{ ++colorReads; *s = sampleData; return colorReadResult; }
ColorSensorColor ColorSensor_Detect(const ColorSensorSample *s)
{ (void)s; return sampleColor; }
void SpeedPi_Reset(void) { ++piResets; RealSpeedPi_Reset(); }
void SpeedPi_Update(float l, float r, float ml, float mr, float dt, float *dl, float *dr)
{
  setLeft = l; setRight = r; ++piCalls;
  lastPiPeriod = dt;
  assert(ml == measuredLeft && mr == measuredRight);
  RealSpeedPi_Update(l, r, ml, mr, dt, dl, dr);
  if (invalidPi) *dl = NAN;
}
static void near_at(float actual, float expected, float tolerance, int line)
{
  if (!isfinite(actual) || fabsf(actual - expected) > tolerance)
  {
    fprintf(stderr, "near at line %d: actual=%g expected=%g tolerance=%g\n",
            line, actual, expected, tolerance);
    abort();
  }
}
#define near(actual, expected, tolerance) near_at(actual, expected, tolerance, __LINE__)
static float speed(float rpm) { return rpm * PI_F * WHEEL_DIAMETER_M / 60; }
static float yaw(void) { return (speed(setRight) - speed(setLeft)) / WHEEL_SPACING_M; }
static void pattern(int a, int b, int c, int d, int e)
{
  const int black[] = {a,b,c,d,e};
  for (int i=0; i<5; ++i) adc[i] = black[i] ? 3000 : 1000;
}
static void drain_uart(void)
{
  unsigned chunks=0U;
  while (uartCount != 0U)
  {
    assert(++chunks < 1024U);
    Robot_ServiceUart();
  }
  assert(wireUsed == 0U);
}
static void task_and_flush(void)
{
  Robot_Task();
  drain_uart();
}
static void tick(void)
{
  now += 10;
  if (!stopped)
    distance += 0.5f * (speed(setLeft) + speed(setRight)) *
                1000.0f * CONTROL_PERIOD_S;
  HAL_TIM_PeriodElapsedCallback(&htim2);
  task_and_flush();
}
static void confirm_load(void)
{
  for (unsigned i=0; i<LOAD_BLACK_CONFIRM_TICKS; ++i) tick();
}
static void setup(void)
{
  wireUsed = maxRuntimeChunk = 0U;
  now = 0; distance = 0; measuredLeft = measuredRight = 60;
  adcOk = true; invalidPi = false;
  delayColorInit = false;
  colorInitResult = COLOR_SENSOR_OK;
  colorReadResult = COLOR_SENSOR_OK;
  memset(&sampleData, 0, sizeof(sampleData));
  colorInitCalls = 0U;
  memset(phaseFrames, 0, sizeof(phaseFrames));
  lastControlFrame[0] = '\0';
  lastWarning[0] = '\0';
  pattern(0,0,1,0,0);
  uint16_t white[] = {1000,1000,1000,1000,1000};
  uint16_t black[] = {3000,3000,3000,3000,3000};
  assert(LineError_SetCalibration(white, black));
  assert(Robot_Init());
  piCalls = piResets = motorCalls = 0;
  stopCalls = colorReads = 0;
}
static void seed_estimator(void)
{
  LineLyapunov_Reset();
  for (int i=0; i<200; ++i)
    LineLyapunov_Update(0, .25f, 50, 70, .01f);
  assert(fabsf(LineLyapunov_GetOmegaRef()) > .1f);
}

static void load_area_telemetry(void)
{
  setup(); tick();
  delayColorInit = true;
  pattern(0,1,1,1,0);
  for (unsigned i=1; i<LOAD_BLACK_CONFIRM_TICKS; ++i) tick();
  lastLogMs = now - UART_LOG_INTERVAL_MS;
  tick();
  assert(process.phase == STOP_LOAD && stopped);
  assert(phaseFrames[STOP_LOAD] == 1U);
  assert(strstr(lastControlFrame, "1000 3000 3000 3000 1000"));
  assert(strstr(lastControlFrame, "||| STOP_LOAD") && strstr(lastControlFrame, "+0.0"));
  assert(strstr(lastControlFrame, "|||     60     60 |||"));

  measuredLeft = measuredRight = 0;
  pattern(0,0,0,1,0); /* Line remains visible while stationary, e2 = +15 mm. */
  for (int i = 0; i < 15; ++i) tick();
  assert(process.phase == READ_COLOR && stopped);
  assert(phaseFrames[STOP_LOAD] >= 2U);
  assert(strstr(lastControlFrame, "+14.9") &&
         strstr(lastControlFrame, "|||      0      0 |||"));
  adcOk = false;
  for (int i = 0; i < 5; ++i) tick();
  assert(process.phase == READ_COLOR && stopped);
  assert(strstr(lastControlFrame, "---") &&
         strstr(lastControlFrame, "|||      0      0 |||"));
  adcOk = true;
  sampleColor = COLOR_SENSOR_RED;
  for (int i = 0; i < 10; ++i)
  {
    now += 120U;
    controlTicks += 12U;
    task_and_flush();
    assert(stopped);
    assert((strstr(lastControlFrame, "+14.9") ||
            strstr(lastControlFrame, "+15.0")) &&
           strstr(lastControlFrame, "|||      0      0 |||"));
    if (i < 9) assert(process.phase == READ_COLOR);
  }
  assert(phaseFrames[READ_COLOR] >= 9U);
  assert(process.phase == RUN_TO_FORK && process.cargoColor == COLOR_SENSOR_RED);
  measuredLeft = measuredRight = 60;
  lastLogMs = now - UART_LOG_INTERVAL_MS;
  tick();
  assert(!stopped && phaseFrames[RUN_TO_FORK] >= 1U);
  unsigned readsAfterColor = colorReads, stopsAfterLoad = stopCalls;
  /* After loading: white pauses; ADC errors cannot resume; valid line resumes automatically. */
  pattern(0,0,0,0,0);
  for (int i=0; i<100; ++i) tick();
  assert(stopped && process.whitePaused && stopCalls == stopsAfterLoad + 1U);
  adcOk = false;
  for (int i=0; i<10; ++i) tick();
  assert(stopped && process.whitePaused);
  adcOk = true; pattern(0,0,1,0,0);
  for (int i=0; i<200; ++i) tick();
  assert(!stopped && process.phase == RUN_TO_FORK);
  assert(colorReads == readsAfterColor && stopCalls == stopsAfterLoad + 1U);
}
static void cleared(void)
{
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRef(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
}
#ifndef ROBOT_UART_TEST_ONLY
static void allocation(void)
{
  float maxSpeed = MOTOR_MAX_RPM / (60.0f / (PI_F * WHEEL_DIAMETER_M));
  for (int i=0; i<=100; ++i)
    for (int j=-100; j<=100; ++j)
    {
      float base = maxSpeed * (i / 100.0f), w = j * .1f, l, r;
      assert(Robot_AllocateWheelRpm(base, &w, &l, &r));
      assert(l >= 0 && r >= 0 && l <= MOTOR_MAX_RPM && r <= MOTOR_MAX_RPM);
      near((speed(l) + speed(r)) / 2, base, 2e-6f);
      near((speed(r) - speed(l)) / WHEEL_SPACING_M, w, 2e-6f);
    }
  float w=4, l, r;
  assert(Robot_AllocateWheelRpm(.55f, &w, &l, &r));
  near(w, 4, 1e-6f);
  near(speed(l), .17f, 1e-6f);
  near(speed(r), .93f, 1e-6f);
  assert(Robot_AllocateWheelRpm(.10f, &w, &l, &r));
  near(w, 2*.10f/WHEEL_SPACING_M, 1e-6f);
  near(l, 0, 1e-5f);
  assert(!Robot_AllocateWheelRpm(maxSpeed+.001f, &w, &l, &r));
  assert(!Robot_AllocateWheelRpm(-.1f, &w, &l, &r));
  assert(!Robot_AllocateWheelRpm(NAN, &w, &l, &r));
  w=NAN; assert(!Robot_AllocateWheelRpm(.25f, &w, &l, &r));
}
static void fork_inner_capture(void)
{
  setup();
  for (int turnLeft=0; turnLeft<=1; ++turnLeft)
  {
    float error;
    bool side, acquired, sample;
    ForkNavigation_Begin();
    if (turnLeft) pattern(0,0,0,0,1);
    else pattern(1,0,0,0,0);
    for (int i=0; i<8; ++i)
    {
      assert(ForkNavigation_Calculate(adc, turnLeft != 0, &error,
                                      &side, &acquired, &sample));
      assert(side && sample && !acquired);
      assert(!ForkNavigation_AdvanceAcquisition(side, acquired));
    }
    if (turnLeft) pattern(0,0,0,1,0);
    else pattern(0,1,0,0,0);
    for (unsigned i=0; i<FORK_ACQUIRED_TICKS+2U; ++i)
    {
      assert(ForkNavigation_Calculate(adc, turnLeft != 0, &error,
                                      &side, &acquired, &sample));
      assert(side && sample && !acquired);
      assert(!ForkNavigation_AdvanceAcquisition(side, acquired));
    }
    pattern(0,0,1,0,0);
    for (unsigned i=0; i<FORK_ACQUIRED_TICKS; ++i)
    {
      assert(ForkNavigation_Calculate(adc, turnLeft != 0, &error,
                                      &side, &acquired, &sample));
      assert(!side && !sample && acquired);
      assert(ForkNavigation_AdvanceAcquisition(side, acquired) ==
             (i+1U == FORK_ACQUIRED_TICKS));
    }
  }
}
static void line_soft_weighting(void)
{
  setup();
  float error;
  pattern(0,0,0,0,0);
  for (unsigned i=0U; i<LINE_SENSOR_COUNT; ++i) adc[i]=1400U;
  assert(!LineError_Calculate(adc,&error)); /* Multiple weak sensors must not create a false line. */
  pattern(0,0,0,0,0);
  adc[2]=1699U;
  assert(LineError_Calculate(adc,&error)); /* Weak line concentrated on T3. */
  near(error,0.0f,1e-7f);
  adc[2]=1700U; /* Exactly the 0.35 threshold. */
  assert(LineError_Calculate(adc,&error));
  near(error,0.0f,1e-7f);

  adc[2]=3000U;
  adc[4]=1400U; /* A weak sensor still contributes its signal above the 0.05 floor. */
  assert(LineError_Calculate(adc,&error));
  /* The reference repository truncates integer position and EMA: 272 -> 149 units. */
  near(error,149.0f*.000015f,1e-7f);
  adc[4]=1080U; /* Below the 0.05 floor, the sensor does not contribute to position. */
  assert(LineError_Calculate(adc,&error));
  near(error,67.0f*.000015f,1e-7f);

  pattern(0,0,0,1,0);
  adc[4]=1400U;
  assert(LineError_CalculateRange(adc,3U,4U,&error));
  near(error,(15.0f*.95f+30.0f*.15f)/1.10f*.001f,1e-7f);
  /* Restoring five sensors or losing line must discard the branch-pair history. */
  pattern(0,0,1,0,0);
  assert(LineError_Calculate(adc,&error));
  near(error,0.0f,1e-7f);
  pattern(0,0,0,0,0);
  assert(!LineError_Calculate(adc,&error));
  pattern(0,0,0,0,1);
  assert(LineError_Calculate(adc,&error));
  near(error,.030f,1e-7f);
}
static void line_sum_precision(void)
{
  setup();
  const uint16_t white[LINE_SENSOR_COUNT]={1000,1000,1000,1000,1000};
  const uint16_t black[LINE_SENSOR_COUNT]={3025,3025,3025,3025,3025};
  assert(LineError_SetCalibration(white,black));
  const uint16_t rounded[LINE_SENSOR_COUNT]={1000,1000,3025,1708,1000};
  const uint32_t sums[LINE_SENSOR_COUNT]={36000,36000,3025U*36U,1708U*36U+35U,36000};
  float error;
  /* The fractional ADC sum raises T4 from 349 to 350/1000. */
  assert(LineError_Calculate(rounded,&error));
  near(error,.003585f,1e-7f);
  LineError_ResetFilter();
  assert(LineError_CalculateSums(sums,&error));
  near(error,.003600f,1e-7f);
}
static void weak_line_recovery(void)
{
  setup();
  const uint16_t white[LINE_SENSOR_COUNT]={43,74,79,83,85};
  const uint16_t black[LINE_SENSOR_COUNT]={2938,2997,2890,2910,3107};
  const uint16_t weakSamples[][LINE_SENSOR_COUNT]={
    {109,109,527,95,106}, /* run_3: 0.1 s, weak T3. */
    {127,620,80,87,90},   /* run_3: 1.4 s, weak T2. */
    {66,106,607,97,108},  /* run_3: 3.6 s, weak T3. */
    {61,103,112,799,175}  /* run_3: 4.6 s, weak T4. */
  };
  const uint16_t blank[LINE_SENSOR_COUNT]={90,100,110,100,100};
  uint32_t sums[LINE_SENSOR_COUNT];
  float error;
  assert(LineError_SetCalibration(white,black));
  for (uint32_t sample=0U; sample<sizeof(weakSamples)/sizeof(weakSamples[0]); ++sample)
  {
    assert(LineError_HasPartialLine(weakSamples[sample]));
    assert(!Robot_AllSensorsWhite(weakSamples[sample]));
    for (uint32_t i=0U; i<LINE_SENSOR_COUNT; ++i)
      sums[i]=(uint32_t)weakSamples[sample][i]*LINE_ADC_OVERSAMPLE;
    assert(LineError_CalculateSums(sums,&error));
  }
  assert(!LineError_HasPartialLine(blank));
  assert(Robot_AllSensorsWhite(blank));
}
static void startup_ramp(void)
{
  setup();
  pattern(0,0,0,0,0);
  for (int i=0; i<60; ++i) tick();
  assert(stopped && !process.distanceStarted);

  pattern(0,0,1,0,0);
  tick();
  near((speed(setLeft) + speed(setRight)) / 2, STARTUP_SPEED_MPS, 1e-6f);
  for (int i=0; i<49; ++i) tick();
  tick();
  near((speed(setLeft) + speed(setRight)) / 2,
       (STARTUP_SPEED_MPS + ROBOT_CRUISE_SPEED_MPS) / 2.0f, 1e-6f);
  for (int i=0; i<49; ++i) tick();
  tick();
  near((speed(setLeft) + speed(setRight)) / 2, .35f, 1e-6f);
  for (int i=0; i<30; ++i) tick();
  near((speed(setLeft) + speed(setRight)) / 2, .35f, 1e-6f);

  /* White pause during acceleration: line reacquisition restarts at low speed. */
  setup();
  for (int i=0; i<30; ++i) tick();
  assert((speed(setLeft) + speed(setRight)) / 2 > STARTUP_SPEED_MPS);
  pattern(0,0,0,0,0);
  for (int i=0; i<5; ++i) tick();
  assert(stopped && process.whitePaused);
  pattern(0,0,1,0,0);
  tick();
  near((speed(setLeft) + speed(setRight)) / 2, STARTUP_SPEED_MPS, 1e-6f);
}
static void startup_offset_acquisition(void)
{
  near(Robot_StartupAcquireYaw(.008f, .35f),
       2.0f*.35f/WHEEL_SPACING_M*(8.0f/15.0f)*(8.0f/15.0f), 1e-6f);
  near(Robot_StartupAcquireYaw(-.023f, .10f),
       -2.0f*.10f/WHEEL_SPACING_M, 1e-6f);
  const uint16_t white[LINE_SENSOR_COUNT] = {26,54,47,34,46};
  const uint16_t black[LINE_SENSOR_COUNT] = {106,103,91,110,115};
  const uint16_t offsetSamples[][LINE_SENSOR_COUNT] = {
    {25,38,38,101,126}, {26,42,94,83,37},
    {28,44,56,96,44}, {25,36,40,41,74}
  };
  setup();
  assert(LineError_SetCalibration(white, black));
  measuredLeft = measuredRight = 0;
  for (unsigned sample = 0U;
       sample < sizeof(offsetSamples)/sizeof(offsetSamples[0]); ++sample)
  {
    memcpy(adc, offsetSamples[sample], sizeof(adc));
    tick();
    assert(process.startupAcquisitionActive);
    assert(yaw() > 0.0f); /* An e3 spike must not reverse steering direction. */
    near(LineLyapunov_GetE3(), 0.0f, 0.0f);
    if (sample == 0U)
    {
      near(setLeft, 0.0f, 1e-5f);
    }
  }
  const uint16_t centered[LINE_SENSOR_COUNT] = {26,54,91,34,46};
  memcpy(adc, centered, sizeof(adc));
  measuredLeft = 54.0f;
  measuredRight = 113.0f; /* e2 has just reached zero, but the body is still rotating. */
  for (unsigned tickIndex = 0U; tickIndex < 105U; ++tickIndex) tick();
  assert(process.startupAcquisitionActive);
  measuredLeft = measuredRight = 80.0f;
  for (unsigned tickIndex = 0U;
       tickIndex < STARTUP_ACQUIRE_CENTER_TICKS; ++tickIndex) tick();
  assert(!process.startupAcquisitionActive);
  assert(lyap.initialized);
  near((speed(setLeft) + speed(setRight)) / 2,
       ROBOT_CRUISE_SPEED_MPS, 1e-6f);

  setup();
  assert(LineError_SetCalibration(white, black));
  measuredLeft = measuredRight = 0;
  const uint16_t leftOffset[LINE_SENSOR_COUNT] = {106,103,47,34,46};
  memcpy(adc, leftOffset, sizeof(adc));
  tick();
  assert(process.startupAcquisitionActive && yaw() < 0.0f);
  near(setRight, 0.0f, 1e-5f);

  setup();
  tick();
  assert(process.startupAcquisitionActive && !lyap.initialized);
  for (unsigned tickIndex = 0U; tickIndex < 101U; ++tickIndex) tick();
  assert(!process.startupAcquisitionActive && lyap.initialized);

  /* Near-center startup sample: previously entered Lyapunov immediately and caused large e3 sign changes. */
  const uint16_t centeredStart[][LINE_SENSOR_COUNT] = {
    {28,40,81,55,35}, {27,56,90,35,38},
    {22,35,63,84,33}, {24,32,83,84,34}
  };
  setup();
  assert(LineError_SetCalibration(white, black));
  measuredLeft = measuredRight = 0;
  for (unsigned sample = 0U;
       sample < sizeof(centeredStart)/sizeof(centeredStart[0]); ++sample)
  {
    memcpy(adc, centeredStart[sample], sizeof(adc));
    tick();
    assert(process.startupAcquisitionActive);
    near(LineLyapunov_GetE3(), 0.0f, 0.0f);
  }
}
static void load_marker(void)
{
  /* Do not slow or stop at the old distance checkpoints. */
  setup();
  for (int i=0; i<101; ++i) tick();
  const float distances[] = {1900.0f, 2100.0f, 5000.0f};
  for (unsigned i = 0; i < sizeof(distances) / sizeof(distances[0]); ++i)
  {
    distance = distances[i]; tick();
    assert(process.phase == RUN_TO_LOAD && !stopped);
    near((speed(setLeft) + speed(setRight)) / 2, ROBOT_CRUISE_SPEED_MPS, 1e-6f);
  }
  /* Missing any of S2/S3/S4 means this is not yet a loading marker. */
  for (unsigned missing = 1; missing <= 3; ++missing)
  {
    setup(); tick();
    pattern(1,1,1,1,1); adc[missing] = 1000;
    for (int j=0; j<10; ++j) tick();
    assert(process.phase == RUN_TO_LOAD && !stopped);
  }
  for (unsigned outsideBlack = 0; outsideBlack <= 1; ++outsideBlack)
  {
    setup(); tick();
    distance = 25; /* Detect the marker even before the old encoder checkpoint. */
    pattern(outsideBlack,1,1,1,outsideBlack);
    seed_estimator(); confirm_load();
    assert(process.phase == STOP_LOAD && stopped);
    cleared();
    pattern(0,0,1,0,0); tick();
    assert(process.phase == STOP_LOAD && stopped);
  }
  /* The black threshold uses calibrated signals, including the exact 0.50 boundary. */
  setup(); tick(); pattern(0,1,1,1,0); adc[2] = 1999;
  tick(); assert(process.phase == RUN_TO_LOAD && !stopped);
  adc[2] = 2000; confirm_load(); assert(process.phase == STOP_LOAD && stopped);
}
static void load_marker_noise(void)
{
  setup(); tick();
  /* A narrow line or 1-2 black samples must not enter READ_COLOR. */
  for (unsigned count=1; count<LOAD_BLACK_CONFIRM_TICKS; ++count)
  {
    pattern(0,1,1,1,0);
    for (unsigned i=0; i<count; ++i) tick();
    assert(process.phase == RUN_TO_LOAD && !stopped);
    pattern(0,0,1,0,0); tick();
    assert(process.loadBlackTicks == 0U);
  }
  /* ADC errors/late ticks break the streak; never join two separated black sequences. */
  if (LOAD_BLACK_CONFIRM_TICKS > 2U)
  {
    pattern(0,1,1,1,0); tick(); tick();
    adcOk=false; tick(); adcOk=true;
    tick(); assert(process.loadBlackTicks == 1U && !stopped);
    now += 20; controlTicks += 2; task_and_flush();
    assert(process.loadBlackTicks == 1U && !stopped);
    pattern(0,0,0,0,0); tick();
    assert(process.loadBlackTicks == 0U && !stopped);
  }
  pattern(0,1,1,1,0);
  for (unsigned i=1; i<LOAD_BLACK_CONFIRM_TICKS; ++i)
  {
    tick(); assert(!stopped && process.phase == RUN_TO_LOAD);
  }
  tick();
  assert(stopped && process.phase == STOP_LOAD && stopCalls == 1U);
  assert(strstr(lastControlFrame, "STOP_LOAD") && strstr(lastControlFrame, "+0.0"));
}
static void mission(ColorSensorColor color)
{
  const float expectedWn = PI_F /
      (LYAP_TP_S * sqrtf(1.0f - LYAP_ZETA * LYAP_ZETA));
  setup();
  for (int i=0; i<101; ++i) tick();
  assert(process.phase == RUN_TO_LOAD && !stopped);
  near((speed(setLeft)+speed(setRight))/2, ROBOT_CRUISE_SPEED_MPS, 1e-6f);
  distance = 2000;
  pattern(0,0,1,1,0); LineLyapunov_Reset(); tick();
  near((speed(setLeft)+speed(setRight))/2, ROBOT_CRUISE_SPEED_MPS, 1e-6f);
  /* The first offset step after straight tracking retains 55% amplitude through EMA. */
  near(yaw(), expectedWn*expectedWn/ROBOT_CRUISE_SPEED_MPS*
              (.55f*.0075f), 1e-6f);
  seed_estimator(); pattern(0,1,1,1,0); confirm_load();
  assert(process.phase == STOP_LOAD && stopped); cleared();
  measuredLeft = measuredRight = 0;
  for (int i=0; i<15; ++i) tick();
  assert(process.phase == READ_COLOR && stopped);
  sampleColor = color;
  for (int i=0; i<10; ++i) { now += 120; task_and_flush(); }
  assert(process.phase == RUN_TO_FORK && process.cargoColor == color); cleared();
  measuredLeft = measuredRight = 60; tick(); /* The loading marker must not stop the robot a second time. */
  assert(process.phase == RUN_TO_FORK && !stopped);
  pattern(0,0,1,0,0); measuredLeft = measuredRight = 60; tick();
  assert(!stopped);
  pattern(1,1,0,1,1);
  for (unsigned i=1; i<FORK_PATTERN_TICKS; ++i)
  {
    tick(); assert(process.phase == RUN_TO_FORK);
  }
  seed_estimator(); unsigned resets=piResets; tick();
  assert(process.phase == FORK); assert(piResets == resets);
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(),
       (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) * ROBOT_CRUISE_SPEED_MPS *
       FORK_INITIAL_CURVATURE_INV_M, 1e-6f);
  float initialOmegaRef = (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) *
                          ROBOT_CRUISE_SPEED_MPS * FORK_INITIAL_CURVATURE_INV_M;
  float e3Star = asinf(LINE_SENSOR_D_M * initialOmegaRef /
                        ROBOT_CRUISE_SPEED_MPS);
  float expectedYaw = (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) *
       (expectedWn * expectedWn / ROBOT_CRUISE_SPEED_MPS * .0075f) + initialOmegaRef +
       (expectedWn * expectedWn / ROBOT_CRUISE_SPEED_MPS) * LINE_SENSOR_D_M * e3Star -
       (2.0f * .69f * expectedWn) * LINE_SENSOR_D_M * initialOmegaRef /
       ROBOT_CRUISE_SPEED_MPS;
  near(yaw(), fminf(FORK_MAX_YAW_RAD_S, fmaxf(-FORK_MAX_YAW_RAD_S, expectedYaw)), 1e-6f);
  near((speed(setLeft)+speed(setRight))/2, ROBOT_CRUISE_SPEED_MPS, 1e-6f);

  /* Side pair -> synthetic center sample -> side pair: never mix reference histories. */
  if (FORK_ACQUIRED_TICKS > 1U)
  {
    seed_estimator(); pattern(0,0,1,0,0); tick();
    cleared(); near(yaw(), 0, 1e-6f); assert(process.phase == FORK);
    if (color == COLOR_SENSOR_RED) pattern(0,0,0,1,1);
    else pattern(1,1,0,0,0);
    tick(); assert(process.phase == FORK);
    near(LineLyapunov_GetE3(), 0, 0);
    near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
    near(LineLyapunov_GetOmegaRef(), initialOmegaRef, 1e-6f);
  }
  /* The opposite side is white, but line only on T1/T5 is too early for handoff. */
  if (color == COLOR_SENSOR_RED) pattern(0,0,0,0,1);
  else pattern(1,0,0,0,0);
  for (int i=0; i<8; ++i) { tick(); assert(process.phase == FORK); }
  /* T3 confirms handoff after the configured streak of valid samples. */
  pattern(0,0,1,0,0);
  for (unsigned i=1; i<FORK_ACQUIRED_TICKS; ++i) { tick(); assert(process.phase == FORK); }
  seed_estimator(); tick();
  assert(process.phase == RUN_TO_END);
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(),
       initialOmegaRef, 1e-6f);
  assert((color == COLOR_SENSOR_RED ? yaw() > 0 : yaw() < 0) &&
         fabsf(yaw()) <= FORK_MAX_YAW_RAD_S + 1e-6f);
  assert(piResets == resets);
  for (int i=0; i<80; ++i) { tick(); assert(process.phase == RUN_TO_END); }
  near(LineLyapunov_GetOmegaRefRaw(), 0, 1e-6f);
  /* Measured straight-line curvature gradually replaces the initial turning reference. */
  assert(LineLyapunov_HasOmegaRefEstimate());
  float residual = LineLyapunov_GetOmegaRef();
  assert(residual * initialOmegaRef > 0 && fabsf(residual) < fabsf(initialOmegaRef));
  LineLyapunov_Reset(); tick();
  near(LineLyapunov_GetOmegaRef(), 0, 1e-6f);
  pattern(1,0,0,0,0); tick();
  assert(process.phase == RUN_TO_END && process.endWhiteTicks == 0U);
  float heldLeft = setLeft, heldRight = setRight;
  unsigned calls = piCalls, drives = motorCalls;
  pattern(0,0,0,0,0);
  for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i)
  {
    tick(); assert(process.phase == RUN_TO_END && !stopped); cleared();
    assert(process.endWhiteTicks == i);
    assert(piCalls == calls && motorCalls == drives);
    near(setLeft, heldLeft, 0); near(setRight, heldRight, 0);
  }
  pattern(0,0,1,0,0); tick();
  assert(process.phase == RUN_TO_END && process.endWhiteTicks == 0U);
  pattern(0,0,0,0,0);
  for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i)
  {
    tick(); assert(process.phase == RUN_TO_END && !stopped); cleared();
  }
  drives = motorCalls;
  tick();
  assert(process.phase == RUN_TO_END && process.whitePaused && stopped);
  assert(strstr(tx, "WHITE PAUSE 5/5") != NULL);
  float stopDistance = distance;
  pattern(0,0,1,0,0);
  for (int i=0; i<10; ++i) tick();
  assert(process.phase == RUN_TO_END && !process.whitePaused && !stopped);
  assert(motorCalls == drives + 10U && distance > stopDistance);
  cleared();
}
static void end_white_confirmation(void)
{
  /* Detect the end at any distance after the branch; any nonwhite sensor resets the streak. */
  for (unsigned sensor = 0; sensor < LINE_SENSOR_COUNT; ++sensor)
  {
    setup(); tick(); Robot_EnterPhase(RUN_TO_END); distance = 0;
    pattern(0,0,0,0,0);
    for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i) { tick(); assert(!stopped && process.phase == RUN_TO_END); }
    adc[sensor] = 1401; /* Signal 0.2005, just above the white threshold. */
    tick(); assert(process.endWhiteTicks == 0U && process.phase == RUN_TO_END);
    for (unsigned i=0; i<LINE_SENSOR_COUNT; ++i) adc[i] = 1400; /* Exactly the 0.20 boundary. */
    for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i) { tick(); assert(!stopped && process.phase == RUN_TO_END); }
    tick(); assert(stopped && process.phase == RUN_TO_END && process.whitePaused);
  }
  /* No line but one sensor is not white: retain PWM, do not finish the mission. */
  setup(); tick(); Robot_EnterPhase(RUN_TO_END); distance = 5000;
  uint16_t white[] = {1000,1000,1000,1000,1000};
  uint16_t black[] = {1020,1020,1020,1020,1020};
  assert(LineError_SetCalibration(white, black));
  pattern(0,0,0,0,0); adc[0] = 1005;
  for (int i=0; i<10; ++i) tick();
  assert(!stopped && process.phase == RUN_TO_END);
  assert(process.endWhiteTicks == 0U && stopCalls == 0U);
}
static void failures(void)
{
  /* No first line yet: wait without producing PWM. */
  setup(); pattern(0,0,0,0,0);
  for (int i=0; i<100; ++i) tick();
  assert(stopped && !process.distanceStarted && stopCalls == 0U && motorCalls == 0U);
  pattern(0,0,1,0,0); tick();
  assert(!stopped && process.distanceStarted);

  setup(); tick(); seed_estimator(); adcOk=false; tick();
  assert(!stopped && stopCalls == 0U); cleared();
  assert(strstr(lastWarning, "ADC READ FAIL; RETRY") != NULL);
  unsigned calls = motorCalls;
  float heldLeft = driveLeft, heldRight = driveRight;
  for (int i=0; i<100; ++i) tick();
  assert(motorCalls == calls && stopCalls == 0U);
  near(driveLeft, heldLeft, 0); near(driveRight, heldRight, 0);
  adcOk=true; tick(); assert(!stopped); cleared();
  seed_estimator(); now+=20; controlTicks+=2; task_and_flush();
  assert(!stopped && stopCalls == 0U);
  near(lastPiPeriod, .02f, 1e-6f); cleared();
  seed_estimator(); calls=piCalls;
  pattern(0,0,0,0,0);
  for (int i=0; i<100; ++i) tick();
  assert(stopped && process.whitePaused && piCalls==calls && stopCalls == 1U); cleared();
  pattern(0,0,1,0,0); tick(); assert(!stopped && !process.whitePaused); cleared();
  setup(); tick();
  measuredRight=NAN; tick();
  assert(!stopped && stopCalls == 0U); cleared();
  measuredRight=60; tick(); assert(!stopped);
  setup(); tick(); heldLeft = driveLeft; heldRight = driveRight;
  invalidPi=true; tick();
  assert(!stopped && stopCalls == 0U); cleared();
  near(driveLeft, heldLeft, 0); near(driveRight, heldRight, 0);
  invalidPi=false; tick(); assert(!stopped);
  setup(); tick();
  Robot_EnterPhase(RUN_TO_END); pattern(0,0,0,0,0);
  for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i) { tick(); assert(process.endWhiteTicks == i); }
  adcOk = false; tick(); assert(process.endWhiteTicks == 0U && !stopped);
  adcOk = true;
  for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i) { tick(); assert(process.phase == RUN_TO_END); }
  tick(); assert(process.phase == RUN_TO_END && process.whitePaused && stopped);
  if (END_WHITE_CONFIRM_TICKS > 1U) /* A single-sample stop has no streak to break. */
  {
    setup(); tick(); Robot_EnterPhase(RUN_TO_END); pattern(0,0,0,0,0);
    for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i) tick();
    now += 20; controlTicks += 2; task_and_flush();
    assert(process.endWhiteTicks == 1U && !stopped && process.phase == RUN_TO_END);
    for (unsigned i=2; i<END_WHITE_CONFIRM_TICKS; ++i) { tick(); assert(process.phase == RUN_TO_END); }
    tick(); assert(process.phase == RUN_TO_END && process.whitePaused && stopped);
  }
  setup(); tick(); seed_estimator(); now+=100; task_and_flush();
  assert(!stopped && stopCalls == 0U); cleared();
  tick(); assert(!stopped);

  /* There is no longer a watchdog stop for no encoder progress within 500 ms. */
  setup(); tick(); measuredLeft = measuredRight = 0;
  for (int i=0; i<100; ++i)
  {
    now += 10; HAL_TIM_PeriodElapsedCallback(&htim2); task_and_flush();
  }
  assert(!stopped && stopCalls == 0U);
  for (int i=0; i<2; ++i)
  {
    setup(); tick(); process.cargoColor=COLOR_SENSOR_RED; Robot_EnterPhase(FORK);
    seed_estimator();
    if (i==0)
    {
      pattern(0,0,0,0,0);
      for (int j=0; j<100; ++j) tick();
      assert(stopped && process.whitePaused && stopCalls == 1U);
    }
    else
    {
      pattern(1,1,0,1,1); now+=12000U; tick();
    }
    assert(process.phase == FORK);
    if (i == 1) assert(!stopped && stopCalls == 0U);
  }

  /* End-of-line white still takes priority when RPM is invalid. */
  setup(); tick(); Robot_EnterPhase(RUN_TO_END); pattern(0,0,0,0,0);
  measuredRight = NAN;
  for (unsigned i=1; i<END_WHITE_CONFIRM_TICKS; ++i) { tick(); assert(!stopped); }
  tick(); assert(stopped && process.phase == RUN_TO_END && process.whitePaused && stopCalls == 1U);

  /* ADC errors break branch confirmation but do not interrupt the motor command. */
  setup(); tick(); process.cargoColor = COLOR_SENSOR_RED;
  ForkNavigation_Begin(); Robot_EnterPhase(FORK);
  pattern(0,0,0,1,0); tick(); /* Remember the selected side first. */
  pattern(0,0,1,0,0);
  for (unsigned i=1; i<FORK_ACQUIRED_TICKS; ++i) tick();
  assert(process.phase == FORK);
  adcOk = false; tick(); assert(!stopped && stopCalls == 0U);
  adcOk = true;
  for (unsigned i=1; i<FORK_ACQUIRED_TICKS; ++i) tick();
  assert(process.phase == FORK);
  tick(); assert(process.phase == RUN_TO_END && !stopped);
}
#endif
static void telemetry(void)
{
  setup();
  process.phase = RUN_TO_END;
  process.cargoColor = COLOR_SENSOR_BLUE;
  process.colorStreak = 10U;
  process.colorSampleValid = true;
  process.lastColorSample = (ColorSensorSample){.red=1234,.green=5678,.blue=65535,.clear=40000};
  uint16_t values[] = {1000,2000,3000,4000,4095};
  lyap.e3 = .125f;
  lyap.omegaRef = -.5f;
  unsigned initial=txCount;
  for (int i=0; i<10; ++i)
  {
    now += 100;
    Robot_LogStatus("RUN_TO_END", values, -.0149f, true, 71.9f, -4.5f);
    assert(txCount == initial+(unsigned)i); /* Formatting does not block on UART. */
    drain_uart();
    assert(txCount == initial+(unsigned)i+1U && txLength<=145U);
    assert(strstr(tx, "1000 2000 3000 4000 4095 ||| RUN_TO_END"));
    assert(strstr(tx, "-14.9   +0.125         -0.500 |||     71     -4 |||  1234  5678 65535 40000 BLUE 10/10"));
    assert(lyap.e3 == .125f && lyap.omegaRef == -.5f);
    Robot_LogStatus("RUN_TO_END", values, 0, true, 60, 60);
    drain_uart();
    assert(txCount == initial+(unsigned)i+1U);
  }
  now = UINT32_MAX - 10U;
  process.colorSampleValid = false;
  process.whitePaused = true;
  Robot_LogStatus("RUN_TO_END", NULL, -.9999f, false, 0, 0);
  drain_uart();
  assert(txLength<=145U && strstr(tx, "4294967285 |||  ---  ---  ---  ---  ---"));
  assert(strstr(tx, "WHITE_PAUSE    ---      ---            --- |||      0      0 |||   ---   ---   ---   ---"));
  now += 100U;
  process.whitePaused = false;
  Robot_LogStatus("RUN_TO_END", values, .0005f, true, 0, 65);
  drain_uart();
  assert(strstr(tx, "89 |||") && strstr(tx, "+0.5   +0.125         -0.500 |||      0     65 |||"));
  now += 100U;
  Robot_LogStatus("RUN_TO_END", values, NAN, true, NAN, INFINITY);
  drain_uart();
  assert(strstr(tx, "RUN_TO_END     ---      ---            --- |||    ---    --- |||"));
  now=UINT32_MAX;
  process.colorSampleValid=true;
  process.lastColorSample=(ColorSensorSample){65535,65535,65535,65535};
  Robot_LogStatus("RUN_TO_LOAD", values, -.9999f, true, -9999, 9999);
  unsigned messages=txCount;
  Robot_ServiceUart(); /* A phase message must not split the in-flight row. */
  Robot_Print("STATE RUN_TO_END\r\n");
  drain_uart();
  assert(txCount == messages+2U);
  assert(strstr(lastControlFrame, "-9999   9999 ||| 65535 65535 65535 65535 BLUE 10/10"));
  assert(strcmp(tx, "STATE RUN_TO_END\r\n") == 0);
  assert(maxRuntimeChunk == UART_TX_CHUNK_SIZE &&
         maxRuntimeChunk*10.0f/115200.0f < CONTROL_PERIOD_S);
  printf("UART SAMPLE: %s", lastControlFrame);

  /* Overflow drops whole messages; wraparound must preserve message boundaries. */
  char event[241]; memset(event, 'X', sizeof(event));
  event[238]='\r'; event[239]='\n'; event[240]='\0';
  messages=txCount;
  Robot_Print(event); Robot_Print(event); Robot_Print(event);
  assert(uartCount == 480U);
  drain_uart();
  assert(txCount == messages+2U && strcmp(tx,event)==0);
}
static void telemetry_before_first_line(void)
{
  setup();
  pattern(0,0,0,0,0);
  for (int i=0; i<10; ++i) tick();
  assert(!process.distanceStarted && phaseFrames[RUN_TO_LOAD] == 1U);
  assert(strstr(lastControlFrame, "RUN_TO_LOAD") &&
         strstr(lastControlFrame, "|||     60     60 |||"));
  for (int i=0; i<10; ++i) tick();
  assert(phaseFrames[RUN_TO_LOAD] >= 2U);
  assert(strstr(lastControlFrame, "RUN_TO_LOAD") && strstr(lastControlFrame, "---"));
}
static void automatic_resume(void)
{
  const RobotPhase phases[] = {RUN_TO_LOAD, RUN_TO_FORK, FORK, RUN_TO_END};
  for (unsigned i=0; i<sizeof(phases)/sizeof(phases[0]); ++i)
  {
    for (int cargo=0; cargo<2; ++cargo)
    {
      setup(); tick();
      ColorSensorColor color = cargo ? COLOR_SENSOR_BLUE : COLOR_SENSOR_RED;
      process.cargoColor = color;
      process.phase = phases[i];
      seed_estimator();
      pattern(0,0,0,0,0);
      for (unsigned j=1; j<END_WHITE_CONFIRM_TICKS; ++j) { tick(); assert(!stopped); }
      tick();
      assert(stopped && process.whitePaused && process.phase == phases[i]);
      assert(stopCalls == 1U && process.cargoColor == color);
      cleared();
      unsigned drives = motorCalls;
      for (int j=0; j<100; ++j) tick();
      assert(stopped && motorCalls == drives && stopCalls == 1U);
      /* ADC errors or invalid RPM must not release the white pause automatically. */
      pattern(0,0,1,0,0); adcOk=false; tick(); adcOk=true;
      assert(stopped && process.whitePaused);
      measuredRight=NAN; tick(); assert(stopped && process.whitePaused);
      measuredRight=60; tick();
      assert(!stopped && !process.whitePaused);
      assert(process.cargoColor == color && colorReads == 0U);
      assert(process.phase == (phases[i] == FORK ? RUN_TO_END : phases[i]));
      near(LineLyapunov_GetOmegaRef(), 0, 0);
      near(yaw(), 0, 1e-6f); /* Do not carry branch curvature/offset across repositioning. */
      tick(); assert(motorCalls == drives+2U);
      /* Allow repeated stop/resume without UART commands or MCU reset. */
      pattern(0,0,0,0,0);
      for (int j=0; j<5; ++j) tick();
      assert(stopped && process.whitePaused && stopCalls == 2U);
      pattern(0,0,1,0,0); tick();
      assert(!stopped && !process.whitePaused && motorCalls == drives+3U);
    }
  }
  /* Repositioning from white directly onto the loading marker must still trigger color reading. */
  setup(); tick(); pattern(0,0,0,0,0);
  for (int j=0; j<5; ++j) tick();
  pattern(0,1,1,1,0); confirm_load();
  assert(stopped && !process.whitePaused && process.phase == STOP_LOAD);
}
static void color_init_retry(void)
{
  setup(); tick(); pattern(0,1,1,1,0); confirm_load();
  measuredLeft = measuredRight = 0;
  colorInitResult = COLOR_SENSOR_NO_DEVICE;
  for (int i=0; i<15; ++i) tick();
  assert(process.phase == STOP_LOAD && stopped && colorInitCalls == 1U);
  for (int i=0; i<99; ++i) tick();
  assert(process.phase == STOP_LOAD && colorInitCalls == 1U);
  colorInitResult = COLOR_SENSOR_OK;
  tick();
  assert(process.phase == READ_COLOR && stopped && colorInitCalls == 2U);
  sampleColor = COLOR_SENSOR_RED;
  for (int i=0; i<10; ++i) { now+=120; task_and_flush(); }
  tick();
  assert(process.phase == RUN_TO_FORK && !stopped);
}
int main(void)
{
#ifndef ROBOT_UART_TEST_ONLY
  allocation(); fork_inner_capture(); line_soft_weighting(); line_sum_precision(); weak_line_recovery(); startup_ramp(); startup_offset_acquisition(); load_marker(); load_marker_noise(); end_white_confirmation();
  mission(COLOR_SENSOR_RED); mission(COLOR_SENSOR_BLUE);
  failures();
#endif
  telemetry(); telemetry_before_first_line(); load_area_telemetry(); automatic_resume(); color_init_retry();
  puts("PASS: UART e2/measured RPM, missing data, queued transmission, colour and white pause/resume");
  return 0;
}
