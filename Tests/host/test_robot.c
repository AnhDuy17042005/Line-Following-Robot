/* Include production orchestration to inspect FSM boundaries without adding
   test hooks to firmware. Only hardware I/O is stubbed; line and control math
   are real. Capture PI inputs while still executing the unchanged PI code. */
#include <assert.h>
#include <float.h>
#include <stdlib.h>
#include "robot_internal.h"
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
static ColorSensorColor sampleColor;
static char tx[256];

uint32_t HAL_GetTick(void) { return now; }
int HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *s, uint16_t n, uint32_t t)
{
  (void)h; (void)t;
  assert(n < sizeof(tx));
  memcpy(tx, s, n); tx[n] = '\0'; txLength = n; ++txCount;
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
bool Motor_Init(void) { stopped = true; return true; }
void Motor_Stop(void) { stopped = true; }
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
  stopped = false; ++motorCalls;
}
void Motor_GetTravelCounts(int32_t *l, int32_t *r) { *l = 100; *r = 100; }
void Motor_GetDriveState(uint32_t *l, uint32_t *r, bool *s)
{ *l = 50; *r = 50; *s = !stopped; }
ColorSensorStatus ColorSensor_Init(uint8_t *id) { (void)id; return COLOR_SENSOR_OK; }
ColorSensorStatus ColorSensor_Read(ColorSensorSample *s)
{ memset(s, 0, sizeof(*s)); return COLOR_SENSOR_OK; }
ColorSensorColor ColorSensor_Detect(const ColorSensorSample *s)
{ (void)s; return sampleColor; }
void SpeedPi_Reset(void) { ++piResets; RealSpeedPi_Reset(); }
void SpeedPi_Update(float l, float r, float ml, float mr, float dt, float *dl, float *dr)
{
  setLeft = l; setRight = r; ++piCalls;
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
static void tick(void)
{
  now += 10;
  if (!stopped)
    distance += 0.5f * (speed(setLeft) + speed(setRight)) *
                1000.0f * CONTROL_PERIOD_S;
  HAL_TIM_PeriodElapsedCallback(&htim2);
  Robot_Task();
}
static void setup(void)
{
  now = 0; distance = 0; measuredLeft = measuredRight = 60;
  adcOk = true; invalidPi = false; lineLostTicks = 0;
  pattern(0,0,1,0,0);
  uint16_t white[] = {1000,1000,1000,1000,1000};
  uint16_t black[] = {3000,3000,3000,3000,3000};
  assert(LineError_SetCalibration(white, black));
  assert(Robot_Init());
  piCalls = piResets = motorCalls = 0;
}
static void seed_estimator(void)
{
  LineLyapunov_Reset();
  for (int i=0; i<80; ++i)
    LineLyapunov_Update(0, .25f, 50, 70, .01f);
  assert(fabsf(LineLyapunov_GetOmegaRef()) > .1f);
}
static void cleared(void)
{
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRef(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
}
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
    for (int i=0; i<5; ++i)
    {
      assert(ForkNavigation_Calculate(adc, turnLeft != 0, &error,
                                      &side, &acquired, &sample));
      assert(side && sample && acquired);
      assert(ForkNavigation_AdvanceAcquisition(side, acquired) == (i==4));
    }
  }
}
static void mission(ColorSensorColor color)
{
  setup(); tick();
  assert(process.phase == RUN_TO_LOAD && !stopped);
  near((speed(setLeft)+speed(setRight))/2, ROBOT_CRUISE_SPEED_MPS, 1e-6f);
  distance = process.loadStopDistanceMm - 100;
  pattern(0,0,1,1,0); LineLyapunov_Reset(); tick();
  near((speed(setLeft)+speed(setRight))/2, .10f, 1e-6f);
  near(yaw(), .452f*.452f/.10f*.0075f, 1e-6f);
  seed_estimator(); distance = process.loadStopDistanceMm; tick();
  assert(process.phase == STOP_LOAD && stopped); cleared();
  measuredLeft = measuredRight = 0;
  for (int i=0; i<15; ++i) tick();
  assert(process.phase == READ_COLOR && stopped);
  sampleColor = color;
  for (int i=0; i<10; ++i) { now += 120; Robot_Task(); }
  assert(process.phase == RUN_TO_FORK && process.cargoColor == color); cleared();
  pattern(0,0,1,0,0); measuredLeft = measuredRight = 60; tick();
  assert(!stopped);
  pattern(1,1,0,1,1);
  tick(); tick(); assert(process.phase == RUN_TO_FORK);
  seed_estimator(); unsigned resets=piResets; tick();
  assert(process.phase == FORK); assert(piResets == resets);
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(),
       (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) * .70f, 1e-6f);
  float initialOmegaRef = (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) * .70f;
  float e3Star = asinf(LINE_SENSOR_D_M * initialOmegaRef /
                        ROBOT_CRUISE_SPEED_MPS);
  near(yaw(), (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) *
       (1.13f * 1.13f / ROBOT_CRUISE_SPEED_MPS * .0075f) + initialOmegaRef +
       (1.13f * 1.13f / ROBOT_CRUISE_SPEED_MPS) * LINE_SENSOR_D_M * e3Star -
       (2.0f * .69f * 1.13f) * LINE_SENSOR_D_M * initialOmegaRef /
       ROBOT_CRUISE_SPEED_MPS,
       1e-6f);
  near((speed(setLeft)+speed(setRight))/2, ROBOT_CRUISE_SPEED_MPS, 1e-6f);

  /* Side pair -> synthetic center -> side pair: no cross-reference history. */
  seed_estimator(); pattern(0,0,1,0,0); tick();
  cleared(); near(yaw(), 0, 1e-6f); assert(process.phase == FORK);
  if (color == COLOR_SENSOR_RED) pattern(0,0,0,1,1);
  else pattern(1,1,0,0,0);
  tick(); assert(process.phase == FORK);
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(), initialOmegaRef, 1e-6f);
  /* Opposite branch clear with only T1/T5 still seeing line is too early. */
  if (color == COLOR_SENSOR_RED) pattern(0,0,0,0,1);
  else pattern(1,0,0,0,0);
  for (int i=0; i<8; ++i) { tick(); assert(process.phase == FORK); }
  /* T3 can confirm the handoff after five consecutive valid ticks. */
  pattern(0,0,1,0,0);
  for (int i=0; i<4; ++i) { tick(); assert(process.phase == FORK); }
  seed_estimator(); tick();
  assert(process.phase == RUN_TO_END);
  near(LineLyapunov_GetE3(), 0, 0);
  near(LineLyapunov_GetOmegaRefRaw(), 0, 0);
  near(LineLyapunov_GetOmegaRef(),
       (color == COLOR_SENSOR_RED ? 1.0f : -1.0f) * .70f, 1e-6f);
  assert((color == COLOR_SENSOR_RED ? yaw() > 0 : yaw() < 0) &&
         fabsf(yaw()) <= .60f + 1e-6f);
  assert(piResets == resets);
  for (int i=0; i<80; ++i) { tick(); assert(process.phase == RUN_TO_END); }
  near(LineLyapunov_GetOmegaRefRaw(), 0, 1e-6f);
  near(LineLyapunov_GetOmegaRef(), 0, 1e-6f);
  LineLyapunov_Reset(); tick();
  near(LineLyapunov_GetOmegaRef(), 0, 1e-6f);
  distance = process.forkDetectedDistanceMm + END_MIN_AFTER_FORK_MM;
  pattern(1,0,0,0,0); tick();
  assert(process.phase == RUN_TO_END && process.endWhiteTicks == 0U);
  pattern(0,0,0,0,0);
  for (int i=0; i<4; ++i)
  {
    tick(); assert(process.phase == RUN_TO_END && !stopped); cleared();
    near((speed(setLeft)+speed(setRight))/2, .10f, 1e-6f);
    near(yaw(), 0, 1e-6f);
  }
  pattern(0,0,1,0,0); tick();
  assert(process.phase == RUN_TO_END && process.endWhiteTicks == 0U);
  pattern(0,0,0,0,0);
  for (int i=0; i<7; ++i)
  {
    tick(); assert(process.phase == RUN_TO_END && !stopped); cleared();
    near((speed(setLeft)+speed(setRight))/2, .10f, 1e-6f);
    near(yaw(), 0, 1e-6f);
  }
  float whiteStart = process.endWhiteStartDistanceMm;
  tick();
  assert(process.phase == END_ADVANCE && !stopped);
  near(process.endAdvanceTargetMm, whiteStart + 150.0f, 1e-5f);
  near((speed(setLeft)+speed(setRight))/2, .10f, 1e-6f);
  near(yaw(), 0, 1e-6f);
  adcOk = false; /* Once white is confirmed, line sensing is no longer used. */
  for (int i=0; i<160 && process.phase == END_ADVANCE; ++i)
  {
    tick();
    assert(!process.fault);
    if (process.phase == END_ADVANCE) assert(!stopped);
  }
  assert(process.phase == STOP_END && stopped && !process.fault);
  near(distance, process.endAdvanceTargetMm, 1.01f);
  assert(strstr(tx, "END BOX STOP") != NULL);
  cleared();
}
static void failures(void)
{
  setup(); tick(); seed_estimator(); adcOk=false; tick();
  assert(stopped && !process.fault); cleared();
  adcOk=true; tick(); assert(!stopped); cleared();
  seed_estimator(); now+=20; controlTicks+=2; Robot_Task();
  assert(stopped && !process.fault); cleared(); tick(); assert(!stopped);
  seed_estimator(); unsigned calls=piCalls, resets=piResets;
  pattern(0,0,0,0,0); tick(); tick();
  assert(!stopped && piCalls==calls && piResets==resets); cleared();
  tick(); assert(stopped && !process.fault && piResets==resets+1);
  pattern(0,0,1,0,0); tick(); assert(!stopped); cleared();
  measuredRight=NAN; tick(); assert(stopped && process.fault); cleared();
  setup(); tick(); invalidPi=true; tick(); assert(stopped && process.fault); cleared();
  setup(); tick(); Robot_EnterPhase(END_ADVANCE);
  process.endAdvanceTargetMm = distance + 150.0f;
  process.lastDistanceMm = distance;
  process.lastEncoderMotionMs = now;
  invalidPi = true; tick();
  assert(stopped && process.fault && strstr(faultMessage, "END ADVANCE PI"));
  setup(); tick(); Robot_EnterPhase(END_ADVANCE);
  process.endAdvanceTargetMm = distance + 150.0f;
  process.lastDistanceMm = distance;
  process.lastEncoderMotionMs = now;
  for (int i=0; i<50; ++i)
  {
    now += 10; HAL_TIM_PeriodElapsedCallback(&htim2); Robot_Task();
  }
  assert(stopped && process.fault && strstr(faultMessage, "END ADVANCE ENCODER STALL"));
  setup(); tick(); distance = 1800.0f; process.forkDetectedDistanceMm = 0.0f;
  Robot_EnterPhase(RUN_TO_END); pattern(0,0,0,0,0);
  for (int i=0; i<4; ++i) { tick(); assert(process.endWhiteTicks == (unsigned)(i+1)); }
  adcOk = false; tick(); assert(process.endWhiteTicks == 0U && stopped);
  adcOk = true;
  for (int i=0; i<7; ++i) { tick(); assert(process.phase == RUN_TO_END); }
  tick(); assert(process.phase == END_ADVANCE);
  setup(); tick(); seed_estimator(); now+=100; Robot_Task();
  assert(stopped && process.fault); cleared();
  for (int i=0; i<2; ++i)
  {
    setup(); tick(); process.cargoColor=COLOR_SENSOR_RED; Robot_EnterPhase(FORK);
    seed_estimator();
    if (i==0)
    {
      pattern(0,0,0,0,0); tick(); tick(); tick();
      assert(strstr(faultMessage, "FORK LINE LOST"));
    }
    else
    {
      pattern(1,1,0,1,1); now+=12000U; tick();
      assert(strstr(faultMessage, "FORK TIMEOUT"));
    }
    assert(stopped && process.fault); cleared();
  }
}
static void telemetry(void)
{
  setup();
  uint16_t values[] = {4095,4095,4095,4095,4095};
  unsigned initial=txCount, controlFrames=0, adcFrames=0;
  for (int i=0; i<10; ++i)
  {
    now += 100;
    Robot_LogStatus("FORK_BLUE", values, -.03f, 333, 333, -9999, 9999, -4);
    assert(txCount==initial+(unsigned)i+1 && txLength<80);
    if (strncmp(tx, "C ", 2)==0)
    {
      char state[16]; int e2,e3,raw,wr,w,sl,sr,ml,mr;
      assert(sscanf(tx, "C %15s %d %d %d %d %d %d,%d %d,%d",
                    state,&e2,&e3,&raw,&wr,&w,&sl,&sr,&ml,&mr)==10);
      assert(strcmp(state,"FORK_BLUE")==0 && e2==-300 && e3==0 && raw==0 && wr==0);
      assert(w==-4000 && sl==333 && sr==333 && ml==-9999 && mr==9999);
      ++controlFrames;
    }
    else { assert(strstr(tx,"A=") && strstr(tx,"E2=")); ++adcFrames; }
    Robot_LogStatus("FORK_BLUE", values, 0, 0, 0, 0, 0, 0);
    assert(txCount==initial+(unsigned)i+1);
  }
  assert(controlFrames==9 && adcFrames==1);
}
int main(void)
{
  allocation(); fork_inner_capture();
  mission(COLOR_SENSOR_RED); mission(COLOR_SENSOR_BLUE);
  failures(); telemetry();
  puts("PASS: 20301 wheel allocations, load/color/resume, both forks and synthetic handoffs, 150mm end advance, line loss, ADC/tick/PI faults, throttled telemetry");
}
