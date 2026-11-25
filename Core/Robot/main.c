#include "main.h"
#include "robot.h"
#include "robot_internal.h"
#include "color_sensor.h"
#include "calibration.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define MOTOR_MAX_RPM 333.0f
#define PI_F 3.14159265f

/* Measure these offsets on the assembled robot before relying on the stop.
   A positive sensor-to-tray offset means the tray is behind the line probe. */
#define LOAD_ZONE_CENTER_MM 2000.0f
#define LOAD_SENSOR_TO_TRAY_MM 100.0f
#define LOAD_BRAKE_LEAD_MM 0.0f
#define LOAD_SLOWDOWN_MM 200.0f
#define LOAD_APPROACH_SPEED_MPS 0.10f

#define END_MIN_AFTER_FORK_MM 1800.0f
#define END_LINE_LOST_TICKS 8U
#define END_WHITE_SIGNAL_MAX 0.20f
#define END_ADVANCE_DISTANCE_MM 200.0f
#define END_ADVANCE_SPEED_MPS 0.20f

#define LINE_LOST_CONFIRM_TICKS 3U
#define LOAD_MIN_SETTLE_MS 150U
#define LOAD_STABLE_TICKS 10U
#define ENCODER_STALL_MS 500U

#define COLOR_SAMPLE_INTERVAL_MS 120U
#define COLOR_CONFIRM_SAMPLES 10U

#define STATUS_HEARTBEAT_MS 1000U

extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart3;

typedef enum
{
  ROBOT_STATUS_INIT,
  ROBOT_STATUS_NO_LINE,
  ROBOT_STATUS_RUNNING,
  ROBOT_STATUS_STOPPED,
  ROBOT_STATUS_ERROR
} RobotStatus;

typedef enum
{
  RUN_TO_LOAD,
  STOP_LOAD,
  READ_COLOR,
  RUN_TO_FORK,
  FORK,
  RUN_TO_END,
  END_ADVANCE,
  STOP_END
} RobotPhase;

typedef struct
{
  RobotPhase phase;
  ColorSensorColor cargoColor;
  ColorSensorColor candidateColor;
  uint8_t colorStreak;
  uint8_t stoppedTicks;
  uint32_t phaseStartedMs;
  uint32_t lastColorSampleMs;
  uint32_t lastEncoderMotionMs;
  float lastDistanceMm;
  float loadStopDistanceMm;
  float forkDetectedDistanceMm;
  float endWhiteStartDistanceMm;
  float endAdvanceTargetMm;
  uint8_t endWhiteTicks;
  bool distanceStarted;
  bool fault;
} RobotProcess;

static volatile uint32_t controlTicks;
static uint32_t processedTicks;
static uint32_t lastControlMs;
static uint32_t lastLogMs;
static uint32_t lastHeartbeatMs;
static volatile RobotStatus robotStatus;
static uint8_t ledTicks;
static RobotProcess process;
static char faultMessage[128];
static bool calibrationMode;
static bool calibrationReported;
static uint8_t lineLostTicks;

static void Robot_Print(const char *message)
{
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)message,
                          (uint16_t)strlen(message), 20U);
}

static const char *Robot_PhaseName(RobotPhase phase)
{
  switch (phase)
  {
    case RUN_TO_LOAD: return "RUN_TO_LOAD";
    case STOP_LOAD: return "STOP_LOAD";
    case READ_COLOR: return "READ_COLOR";
    case RUN_TO_FORK: return "RUN_TO_FORK";
    case FORK: return "FORK";
    case RUN_TO_END: return "RUN_TO_END";
    case END_ADVANCE: return "END_ADVANCE";
    case STOP_END: return "STOP_END";
    default: return "UNKNOWN";
  }
}

static void Robot_EnterPhase(RobotPhase phase)
{
  char message[48];
  process.phase = phase;
  process.phaseStartedMs = HAL_GetTick();
  (void)snprintf(message, sizeof(message), "STATE %s\r\n",
                 Robot_PhaseName(phase));
  Robot_Print(message);
}

static void Robot_Fault(const char *message)
{
  Motor_Stop();
  LineLyapunov_Reset();
  SpeedPi_Reset();
  process.fault = true;
  robotStatus = ROBOT_STATUS_ERROR;
  (void)snprintf(faultMessage, sizeof(faultMessage), "%s", message);
  Robot_Print(faultMessage);
}

static void Robot_LogHeartbeat(void)
{
  if (!process.fault && process.phase != STOP_LOAD &&
      process.phase != READ_COLOR && process.phase != STOP_END)
  {
    return;
  }

  uint32_t nowMs = HAL_GetTick();
  if (nowMs - lastHeartbeatMs < STATUS_HEARTBEAT_MS)
  {
    return;
  }
  lastHeartbeatMs = nowMs;
  if (process.fault)
  {
    Robot_Print(faultMessage);
    return;
  }

  const char *cargoName = process.cargoColor == COLOR_SENSOR_RED ? "RED" :
                          process.cargoColor == COLOR_SENSOR_BLUE ? "BLUE" :
                          "NONE";
  char message[96];
  (void)snprintf(message, sizeof(message),
                 "STATE %s D=%d mm CARGO=%s COLOR=%u/%u STOP=%u/%u\r\n",
                 Robot_PhaseName(process.phase), (int)Motor_GetDistanceMm(),
                 cargoName, (unsigned)process.colorStreak,
                 (unsigned)COLOR_CONFIRM_SAMPLES,
                 (unsigned)process.stoppedTicks,
                 (unsigned)LOAD_STABLE_TICKS);
  Robot_Print(message);
}

static void Robot_PrintLogHeader(void)
{
  Robot_Print("A=T1..T5 E2=0.1mm D=mm; E3=mrad RAW/WR/W=mrad/s S/M=RPM\r\n");
  Robot_Print("C: STATE E2 E3 RAW WR W SET_L,SET_R MEAS_L,MEAS_R (same sample)\r\n");
}

/* Bound diagnostic conversion only; never feed rounded values into control. */
static int Robot_LogScaled(float value, float scale)
{
  float scaled = value * scale;
  if (!isfinite(scaled))
  {
    return 0;
  }
  return (int)fminf(9999.0f, fmaxf(-9999.0f, scaled));
}

static void Robot_LogStatus(const char *state,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float errorMeters, float leftSetRpm,
                            float rightSetRpm, float leftRpm, float rightRpm,
                            float yawRate)
{
  uint32_t nowMs = HAL_GetTick();
  if (nowMs - lastLogMs < 100U)
  {
    return;
  }
  lastLogMs = nowMs;

  /* One short frame per 100 ms; every tenth valid frame carries raw ADC.
     Control fields share one sample so a steering transient can be diagnosed.
     Positional fields keep even the worst-case frame below 80 bytes. */
  static uint8_t frameCount;
  char message[80];
  int length;
  int distanceMm = process.distanceStarted ? (int)Motor_GetDistanceMm() : 0;
  if (values == NULL)
  {
    length = snprintf(message, sizeof(message), "D=%d %s\r\n", distanceMm, state);
  }
  else if (++frameCount < 10U)
  {
    length = snprintf(message, sizeof(message),
                      "C %s %d %d %d %d %d %d,%d %d,%d\r\n",
                      state, Robot_LogScaled(errorMeters, 10000.0f),
                      Robot_LogScaled(LineLyapunov_GetE3(), 1000.0f),
                      Robot_LogScaled(LineLyapunov_GetOmegaRefRaw(), 1000.0f),
                      Robot_LogScaled(LineLyapunov_GetOmegaRef(), 1000.0f),
                      Robot_LogScaled(yawRate, 1000.0f),
                      Robot_LogScaled(leftSetRpm, 1.0f),
                      Robot_LogScaled(rightSetRpm, 1.0f),
                      Robot_LogScaled(leftRpm, 1.0f),
                      Robot_LogScaled(rightRpm, 1.0f));

  }
  else
  {
    length = snprintf(message, sizeof(message),
                      "A=%u,%u,%u,%u,%u E2=%d D=%d %s\r\n",
                      (unsigned)values[0], (unsigned)values[1],
                      (unsigned)values[2], (unsigned)values[3],
                      (unsigned)values[4],
                      Robot_LogScaled(errorMeters, 10000.0f), distanceMm, state);
    frameCount = 0U;
  }
  if (length > 0 && length < (int)sizeof(message))
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message,
                            (uint16_t)length, 20U);
  }
}

/* Limit yaw before wheel allocation, preserving the requested mean speed.
   A base speed above the wheel limit has no feasible solution: stop explicitly. */
static bool Robot_AllocateWheelRpm(float baseSpeed, float *yawRate,
                                   float *leftSetRpm, float *rightSetRpm)
{
  const float rpmPerMeterPerSecond = 60.0f / (PI_F * WHEEL_DIAMETER_M);
  const float maxSpeed = MOTOR_MAX_RPM / rpmPerMeterPerSecond;
  if (!isfinite(baseSpeed) || baseSpeed < 0.0f || baseSpeed > maxSpeed ||
      !isfinite(*yawRate))
  {
    return false;
  }
  float yawLimit = 2.0f * fminf(baseSpeed, maxSpeed - baseSpeed) /
                   WHEEL_SPACING_M;
  *yawRate = fminf(yawLimit, fmaxf(-yawLimit, *yawRate));
  float leftSpeed = baseSpeed - 0.5f * WHEEL_SPACING_M * *yawRate;
  float rightSpeed = baseSpeed + 0.5f * WHEEL_SPACING_M * *yawRate;
  /* Only remove floating-point roundoff at the already-enforced bounds. */
  *leftSetRpm = fminf(MOTOR_MAX_RPM, fmaxf(0.0f, leftSpeed * rpmPerMeterPerSecond));
  *rightSetRpm = fminf(MOTOR_MAX_RPM, fmaxf(0.0f, rightSpeed * rpmPerMeterPerSecond));
  return true;
}

static bool Robot_AllSensorsWhite(const uint16_t values[LINE_SENSOR_COUNT])
{
  float signals[LINE_SENSOR_COUNT];
  if (!LineError_GetSignals(values, signals))
  {
    return false;
  }
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    if (signals[index] > END_WHITE_SIGNAL_MAX)
    {
      return false;
    }
  }
  return true;
}

static void Robot_EndDriveStraight(float leftMeasuredRpm,
                                   float rightMeasuredRpm, float periodSeconds,
                                   const char *state)
{
  float yawRate = 0.0f;
  float leftSetRpm;
  float rightSetRpm;
  if (!Robot_AllocateWheelRpm(END_ADVANCE_SPEED_MPS, &yawRate,
                              &leftSetRpm, &rightSetRpm))
  {
    Robot_Fault("INFEASIBLE END ADVANCE COMMAND; MOTORS STOPPED\r\n");
    return;
  }
  float leftDutyPercent;
  float rightDutyPercent;
  SpeedPi_Update(leftSetRpm, rightSetRpm,
                 leftMeasuredRpm, rightMeasuredRpm, periodSeconds,
                 &leftDutyPercent, &rightDutyPercent);
  if (!isfinite(leftDutyPercent) || !isfinite(rightDutyPercent) ||
      leftDutyPercent < 0.0f || leftDutyPercent > 100.0f ||
      rightDutyPercent < 0.0f || rightDutyPercent > 100.0f)
  {
    Robot_Fault("INVALID END ADVANCE PI OUTPUT; MOTORS STOPPED\r\n");
    return;
  }
  Motor_SetDuty(leftDutyPercent, rightDutyPercent);
  robotStatus = ROBOT_STATUS_RUNNING;
  Robot_LogStatus(state, NULL, 0.0f, leftSetRpm, rightSetRpm,
                  leftMeasuredRpm, rightMeasuredRpm, 0.0f);
}

static void Robot_EndAdvanceTask(float distanceMm, float leftMeasuredRpm,
                                 float rightMeasuredRpm, float periodSeconds)
{
  if (distanceMm >= process.endAdvanceTargetMm)
  {
    Motor_Stop();
    SpeedPi_Reset();
    robotStatus = ROBOT_STATUS_STOPPED;
    Robot_EnterPhase(STOP_END);
    char message[72];
    (void)snprintf(message, sizeof(message),
                   "END BOX STOP D=%d mm TARGET=%d mm\r\n",
                   (int)distanceMm, (int)process.endAdvanceTargetMm);
    Robot_Print(message);
    return;
  }

  if (distanceMm > process.lastDistanceMm + 0.05f)
  {
    process.lastEncoderMotionMs = HAL_GetTick();
  }
  process.lastDistanceMm = distanceMm;
  if (HAL_GetTick() - process.lastEncoderMotionMs >= ENCODER_STALL_MS)
  {
    Robot_Fault("END ADVANCE ENCODER STALL; MOTORS STOPPED\r\n");
    return;
  }

  Robot_EndDriveStraight(leftMeasuredRpm, rightMeasuredRpm, periodSeconds,
                         "END_ADVANCE");
}

static void Robot_ReadColorTask(void)
{
  uint32_t nowMs = HAL_GetTick();
  if (nowMs - process.lastColorSampleMs < COLOR_SAMPLE_INTERVAL_MS)
  {
    return;
  }
  process.lastColorSampleMs = nowMs;

  ColorSensorSample sample;
  ColorSensorStatus result = ColorSensor_Read(&sample);
  if (result == COLOR_SENSOR_NOT_READY)
  {
    return; /* No new conversion yet; do not count the same sample twice. */
  }
  if (result != COLOR_SENSOR_OK)
  {
    process.candidateColor = COLOR_SENSOR_NONE;
    process.colorStreak = 0U;
    Robot_Print("COLOR READ ERROR; streak reset\r\n");
    return;
  }

  ColorSensorColor color = ColorSensor_Detect(&sample);
  if (color == COLOR_SENSOR_NONE)
  {
    process.candidateColor = COLOR_SENSOR_NONE;
    process.colorStreak = 0U;
  }
  else if (color == process.candidateColor)
  {
    ++process.colorStreak;
  }
  else
  {
    process.candidateColor = color;
    process.colorStreak = 1U;
  }

  char message[96];
  const char *colorName = color == COLOR_SENSOR_RED ? "RED" :
                          color == COLOR_SENSOR_BLUE ? "BLUE" : "NONE";
  (void)snprintf(message, sizeof(message),
                 "COLOR R=%u G=%u B=%u C=%u %s %u/%u\r\n",
                 (unsigned)sample.red, (unsigned)sample.green,
                 (unsigned)sample.blue, (unsigned)sample.clear,
                 colorName, (unsigned)process.colorStreak,
                 (unsigned)COLOR_CONFIRM_SAMPLES);
  Robot_Print(message);

  if (process.colorStreak >= COLOR_CONFIRM_SAMPLES)
  {
    process.cargoColor = color;
    Robot_Print(color == COLOR_SENSOR_RED ? "CARGO RED\r\n" :
                "CARGO BLUE\r\n");
    /* Restart the movement watchdog after the deliberate stop for color. */
    LineLyapunov_Reset();
    SpeedPi_Reset();
    process.lastDistanceMm = Motor_GetDistanceMm();
    process.lastEncoderMotionMs = HAL_GetTick();
    ForkNavigation_Reset();
    lineLostTicks = 0U;
    Robot_EnterPhase(RUN_TO_FORK);
    processedTicks = controlTicks;
    lastControlMs = HAL_GetTick();
    Robot_Print("RESUME LINE FOLLOWING; CARGO SAVED\r\n");
  }
}

static void Robot_StopLoadTask(float leftRpm, float rightRpm)
{
  Motor_Stop();
  if (leftRpm > -4.6f && leftRpm < 4.6f &&
      rightRpm > -4.6f && rightRpm < 4.6f)
  {
    if (process.stoppedTicks < LOAD_STABLE_TICKS)
    {
      ++process.stoppedTicks;
    }
  }
  else
  {
    process.stoppedTicks = 0U;
  }

  if (process.stoppedTicks < LOAD_STABLE_TICKS ||
      HAL_GetTick() - process.phaseStartedMs < LOAD_MIN_SETTLE_MS)
  {
    return;
  }

  char message[64];
  (void)snprintf(message, sizeof(message), "LOAD STOP AT %d mm\r\n",
                 (int)Motor_GetDistanceMm());
  Robot_Print(message);

  ColorSensorStatus result = ColorSensor_Init(NULL);
  if (result != COLOR_SENSOR_OK)
  {
    (void)snprintf(message, sizeof(message),
                   "COLOR INIT FAIL status=%d\r\n", (int)result);
    Robot_Fault(message);
    return;
  }
  process.lastColorSampleMs = HAL_GetTick() - COLOR_SAMPLE_INTERVAL_MS;
  Robot_EnterPhase(READ_COLOR);
}

bool Robot_Init(void)
{
  memset(&process, 0, sizeof(process));
  process.cargoColor = COLOR_SENSOR_NONE;
  process.candidateColor = COLOR_SENSOR_NONE;
  process.loadStopDistanceMm = LOAD_ZONE_CENTER_MM +
                               LOAD_SENSOR_TO_TRAY_MM - LOAD_BRAKE_LEAD_MM;
  controlTicks = 0U;
  processedTicks = 0U;
  robotStatus = ROBOT_STATUS_INIT;
  ledTicks = 0U;
  ForkNavigation_Reset();
  LineLyapunov_Reset();
  SpeedPi_Reset();
  Robot_Print("ROBOT INIT MOTOR DIR CHECK 1\r\n");

  if (!Motor_Init())
  {
    Motor_Stop();
    Robot_Print("MOTOR INIT FAIL\r\n");
    return false;
  }
  if (!LineSensor_Init())
  {
    Motor_Stop();
    Robot_Print("ADC INIT FAIL\r\n");
    return false;
  }
  {
    char message[40];
    (void)snprintf(message, sizeof(message), "BOOT RCC_CSR=%08lX\r\n",
                   (unsigned long)Calibration_GetBootResetFlags());
    Robot_Print(message);
  }
  calibrationMode = !Calibration_Init();
  calibrationReported = false;
  if (calibrationMode)
  {
    Motor_Stop();
    Robot_Print("LINE CAL: MOVE ALL 5 SENSORS OVER WHITE AND BLACK FOR 10 S\r\n");
    return true;
  }
  Robot_Print("LINE CAL: LOADED FROM FLASH; ROBOT READY\r\n");
  Robot_PrintLogHeader();
  Robot_EnterPhase(RUN_TO_LOAD);
  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
    Motor_Stop();
    Robot_Print("TIM2 START FAIL\r\n");
    return false;
  }
  lastControlMs = HAL_GetTick();
  lastLogMs = lastControlMs;
  lastHeartbeatMs = lastControlMs;
  process.lastEncoderMotionMs = lastControlMs;
  robotStatus = ROBOT_STATUS_NO_LINE;
  return true;
}

void Robot_Task(void)
{
  if (calibrationMode)
  {
    CalibrationStatus result = Calibration_Task();
    if (result != CALIBRATION_IN_PROGRESS && !calibrationReported)
    {
      calibrationReported = true;
      Robot_Print(result == CALIBRATION_SAVED ?
                  "LINE CAL SAVED; POWER OFF CONTROL, PLACE AT START, POWER ON\r\n" :
                  "LINE CAL FAILED; CHECK ALL 5 SENSORS, THEN PRESS RESET\r\n");
    }
    return;
  }
  Robot_LogHeartbeat();
  if (process.fault)
  {
    return;
  }
  if (process.phase == READ_COLOR)
  {
    Robot_ReadColorTask();
    return;
  }
  if (process.phase != RUN_TO_LOAD && process.phase != STOP_LOAD &&
      process.phase != RUN_TO_FORK && process.phase != FORK &&
      process.phase != RUN_TO_END && process.phase != END_ADVANCE)
  {
    return;
  }

  uint32_t currentTicks = controlTicks;
  if (currentTicks == processedTicks)
  {
    if (HAL_GetTick() - lastControlMs >= 100U)
    {
      Robot_Fault("NO TIM2 TICK; MOTORS STOPPED\r\n");
    }
    return;
  }
  lastControlMs = HAL_GetTick();

  uint32_t elapsedTicks = currentTicks - processedTicks;
  processedTicks = currentTicks;

  uint16_t lineValues[LINE_SENSOR_COUNT];
  float errorMeters;
  float leftMeasuredRpm;
  float rightMeasuredRpm;
  float leftDutyPercent;
  float rightDutyPercent;
  float periodSeconds = CONTROL_PERIOD_S * (float)elapsedTicks;

  if (!isfinite(periodSeconds) || periodSeconds <= 0.0f)
  {
    Robot_Fault("INVALID CONTROL PERIOD; MOTORS STOPPED\r\n");
    return;
  }
  Motor_ReadSpeed(periodSeconds, &leftMeasuredRpm, &rightMeasuredRpm);
  if (!isfinite(leftMeasuredRpm) || !isfinite(rightMeasuredRpm))
  {
    Robot_Fault("INVALID WHEEL SPEED; MOTORS STOPPED\r\n");
    return;
  }
  if (elapsedTicks != 1U)
  {
    Motor_Stop();
    LineLyapunov_Reset();
    SpeedPi_Reset();
    process.endWhiteTicks = 0U;
    robotStatus = ROBOT_STATUS_ERROR;
    Robot_LogStatus("MISSED TICK", NULL, 0.0f, 0.0f, 0.0f,
                    0.0f, 0.0f, 0.0f);
    return;
  }

  if (process.phase == STOP_LOAD)
  {
    Robot_StopLoadTask(leftMeasuredRpm, rightMeasuredRpm);
    return;
  }

  float distanceMm = Motor_GetDistanceMm();
  if (process.phase == END_ADVANCE)
  {
    Robot_EndAdvanceTask(distanceMm, leftMeasuredRpm, rightMeasuredRpm,
                         periodSeconds);
    return;
  }
  if (process.phase == RUN_TO_LOAD && process.distanceStarted &&
      distanceMm >= process.loadStopDistanceMm)
  {
    Motor_Stop();
    LineLyapunov_Reset();
    SpeedPi_Reset();
    process.stoppedTicks = 0U;
    robotStatus = ROBOT_STATUS_STOPPED;
    Robot_EnterPhase(STOP_LOAD);
    return;
  }

  if (!LineSensor_Read(lineValues))
  {
    Motor_Stop();
    LineLyapunov_Reset();
    SpeedPi_Reset();
    process.endWhiteTicks = 0U;
    process.lastEncoderMotionMs = HAL_GetTick();
    robotStatus = ROBOT_STATUS_ERROR;
    Robot_LogStatus("ADC READ FAIL", NULL, 0.0f, 0.0f, 0.0f,
                    0.0f, 0.0f, 0.0f);
    return;
  }

  if (process.phase == RUN_TO_FORK)
  {
    if (ForkNavigation_PatternConfirmed(lineValues))
    {
      if (process.cargoColor != COLOR_SENSOR_RED &&
          process.cargoColor != COLOR_SENSOR_BLUE)
      {
        Robot_Fault("FORK COLOR MISSING; MOTORS STOPPED\r\n");
        return;
      }
      ForkNavigation_Begin();
      process.forkDetectedDistanceMm = distanceMm;
      lineLostTicks = 0U;
      LineLyapunov_Reset();
      Robot_EnterPhase(FORK);
      char message[128];
      (void)snprintf(message, sizeof(message),
                     "FORK SELECT %s D=%d mm A=%u,%u,%u,%u,%u\r\n",
                     process.cargoColor == COLOR_SENSOR_RED ? "RED LEFT" :
                     "BLUE RIGHT", (int)distanceMm,
                     (unsigned)lineValues[0], (unsigned)lineValues[1],
                     (unsigned)lineValues[2], (unsigned)lineValues[3],
                     (unsigned)lineValues[4]);
      Robot_Print(message);
    }
  }

  bool endAreaEligible = process.phase == RUN_TO_END &&
                         distanceMm - process.forkDetectedDistanceMm >=
                         END_MIN_AFTER_FORK_MM;
  if (endAreaEligible && Robot_AllSensorsWhite(lineValues))
  {
    if (process.endWhiteTicks == 0U)
    {
      process.endWhiteStartDistanceMm = distanceMm;
      process.endAdvanceTargetMm = distanceMm + END_ADVANCE_DISTANCE_MM;
      SpeedPi_Reset();
    }
    if (process.endWhiteTicks < END_LINE_LOST_TICKS)
    {
      ++process.endWhiteTicks;
    }
    lineLostTicks = 0U;
    LineLyapunov_Reset();
    if (process.endWhiteTicks < END_LINE_LOST_TICKS)
    {
      Robot_EndDriveStraight(leftMeasuredRpm, rightMeasuredRpm, periodSeconds,
                             "END_WHITE");
      return;
    }
    Robot_EnterPhase(END_ADVANCE);
    char message[88];
    (void)snprintf(message, sizeof(message),
                   "END WHITE CONFIRMED D=%d mm TARGET=%d mm\r\n",
                   (int)process.endWhiteStartDistanceMm,
                   (int)process.endAdvanceTargetMm);
    Robot_Print(message);
    Robot_EndAdvanceTask(distanceMm, leftMeasuredRpm, rightMeasuredRpm,
                         periodSeconds);
    return;
  }
  process.endWhiteTicks = 0U;

  bool selectedSideSeen = false;
  bool branchAcquired = false;
  bool estimatorSampleValid = true;
  bool lineValid = process.phase == FORK ?
                   ForkNavigation_Calculate(lineValues,
                                            process.cargoColor == COLOR_SENSOR_RED,
                                            &errorMeters, &selectedSideSeen,
                                            &branchAcquired, &estimatorSampleValid) :
                   LineError_Calculate(lineValues, &errorMeters);
  if (!lineValid)
  {
    uint8_t lostLimit = endAreaEligible ? END_LINE_LOST_TICKS :
                        LINE_LOST_CONFIRM_TICKS;
    if (lineLostTicks < lostLimit)
    {
      ++lineLostTicks;
    }
    if (process.distanceStarted && lineLostTicks < lostLimit)
    {
      /* Keep the previous PWM briefly across a gap in the painted line. */
      LineLyapunov_Reset();
      return;
    }
    Motor_Stop();
    LineLyapunov_Reset();
    SpeedPi_Reset();
    if (process.phase == FORK)
    {
      char message[112];
      (void)snprintf(message, sizeof(message),
                     "FORK LINE LOST D=%d A=%u,%u,%u,%u,%u; STOPPED\r\n",
                     (int)distanceMm, (unsigned)lineValues[0],
                     (unsigned)lineValues[1], (unsigned)lineValues[2],
                     (unsigned)lineValues[3], (unsigned)lineValues[4]);
      Robot_Fault(message);
      return;
    }
    if (endAreaEligible)
    {
      robotStatus = ROBOT_STATUS_STOPPED;
      Robot_EnterPhase(STOP_END);
      char message[64];
      (void)snprintf(message, sizeof(message),
                     "END LINE EXIT D=%d mm; MOTORS STOPPED\r\n",
                     (int)distanceMm);
      Robot_Print(message);
      return;
    }
    process.lastEncoderMotionMs = HAL_GetTick();
    robotStatus = ROBOT_STATUS_NO_LINE;
    Robot_LogStatus("NO LINE", lineValues, 0.0f, 0.0f, 0.0f,
                    leftMeasuredRpm, rightMeasuredRpm, 0.0f);
    return;
  }
  lineLostTicks = 0U;

  if (process.phase == FORK)
  {
    if (ForkNavigation_TimedOut(HAL_GetTick() - process.phaseStartedMs))
    {
      Robot_Fault("FORK TIMEOUT; BRANCH NOT ACQUIRED; MOTORS STOPPED\r\n");
      return;
    }
    if (ForkNavigation_AdvanceAcquisition(selectedSideSeen, branchAcquired))
    {
      uint32_t forkDurationMs = HAL_GetTick() - process.phaseStartedMs;
      LineLyapunov_Reset();
      ForkNavigation_BeginExit();
      Robot_EnterPhase(RUN_TO_END);
      char message[128];
      (void)snprintf(message, sizeof(message),
                     "FORK BRANCH ACQUIRED T=%lu ms D=%d mm A=%u,%u,%u,%u,%u; TO_END\r\n",
                     (unsigned long)forkDurationMs, (int)distanceMm,
                     (unsigned)lineValues[0], (unsigned)lineValues[1],
                     (unsigned)lineValues[2], (unsigned)lineValues[3],
                     (unsigned)lineValues[4]);
      Robot_Print(message);
      estimatorSampleValid = true;
      if (!LineError_Calculate(lineValues, &errorMeters))
      {
        Robot_Fault("FORK EXIT LINE LOST; MOTORS STOPPED\r\n");
        return;
      }
    }
  }

  if (!process.distanceStarted)
  {
    /* The first valid line marks the start of motion and the 2000 mm route. */
    Motor_ResetDistance();
    process.distanceStarted = true;
    process.lastDistanceMm = 0.0f;
    process.lastEncoderMotionMs = HAL_GetTick();
    distanceMm = 0.0f;
    Robot_Print("DISTANCE START 0 mm\r\n");
  }

  if (distanceMm > process.lastDistanceMm + 0.05f)
  {
    process.lastEncoderMotionMs = HAL_GetTick();
  }
  process.lastDistanceMm = distanceMm;
  if (HAL_GetTick() - process.lastEncoderMotionMs >= ENCODER_STALL_MS)
  {
    int32_t leftCounts;
    int32_t rightCounts;
    uint32_t leftPwmPercent;
    uint32_t rightPwmPercent;
    bool standbyEnabled;
    char message[128];
    Motor_GetTravelCounts(&leftCounts, &rightCounts);
    Motor_GetDriveState(&leftPwmPercent, &rightPwmPercent, &standbyEnabled);
    (void)snprintf(message, sizeof(message),
                   "ENCODER STALL D=%d L=%ld R=%ld PWM=%lu/%lu STBY=%u A=%u,%u,%u,%u,%u\r\n",
                   (int)distanceMm, (long)leftCounts, (long)rightCounts,
                   (unsigned long)leftPwmPercent,
                   (unsigned long)rightPwmPercent,
                   standbyEnabled ? 1U : 0U,
                   (unsigned)lineValues[0], (unsigned)lineValues[1],
                   (unsigned)lineValues[2], (unsigned)lineValues[3],
                   (unsigned)lineValues[4]);
    Robot_Fault(message);
    return;
  }

  float baseSpeed = ROBOT_CRUISE_SPEED_MPS;
  if (process.phase == RUN_TO_LOAD &&
      distanceMm >= process.loadStopDistanceMm - LOAD_SLOWDOWN_MM)
  {
    baseSpeed = LOAD_APPROACH_SPEED_MPS;
  }
  else if (process.phase == FORK)
  {
    baseSpeed = ForkNavigation_SpeedMps();
  }
  if (!isfinite(errorMeters))
  {
    Robot_Fault("INVALID LINE ERROR; MOTORS STOPPED\r\n");
    return;
  }
  float yawRate = process.phase == FORK ?
                  ForkNavigation_UpdateYaw(errorMeters, estimatorSampleValid,
                                           process.cargoColor == COLOR_SENSOR_RED,
                                           leftMeasuredRpm, rightMeasuredRpm,
                                           periodSeconds) :
                  process.phase == RUN_TO_END ?
                  ForkNavigation_UpdateExitYaw(
                      errorMeters, process.cargoColor == COLOR_SENSOR_RED,
                      baseSpeed, leftMeasuredRpm, rightMeasuredRpm,
                      periodSeconds) :
                  LineLyapunov_Update(errorMeters, baseSpeed,
                                      leftMeasuredRpm, rightMeasuredRpm,
                                      periodSeconds);
  if (!isfinite(yawRate))
  {
    Robot_Fault("INVALID LYAPUNOV OUTPUT; MOTORS STOPPED\r\n");
    return;
  }
  float leftSetRpm;
  float rightSetRpm;
  if (!Robot_AllocateWheelRpm(baseSpeed, &yawRate, &leftSetRpm, &rightSetRpm))
  {
    Robot_Fault("INFEASIBLE WHEEL COMMAND; MOTORS STOPPED\r\n");
    return;
  }

  SpeedPi_Update(leftSetRpm, rightSetRpm,
                 leftMeasuredRpm, rightMeasuredRpm, periodSeconds,
                 &leftDutyPercent, &rightDutyPercent);
  if (!isfinite(leftDutyPercent) || !isfinite(rightDutyPercent) ||
      leftDutyPercent < 0.0f || leftDutyPercent > 100.0f ||
      rightDutyPercent < 0.0f || rightDutyPercent > 100.0f)
  {
    Robot_Fault("INVALID PI OUTPUT; MOTORS STOPPED\r\n");
    return;
  }
  Motor_SetDuty(leftDutyPercent, rightDutyPercent);
  robotStatus = ROBOT_STATUS_RUNNING;
  const char *state = process.phase == RUN_TO_FORK ? "TO_FORK" :
                      process.phase == FORK ?
                      (process.cargoColor == COLOR_SENSOR_RED ?
                       "FORK_RED" : "FORK_BLUE") :
                      process.phase == RUN_TO_END ? "TO_END" : "TO_LOAD";
  Robot_LogStatus(state,
                  lineValues, errorMeters, leftSetRpm,
                  rightSetRpm, leftMeasuredRpm,
                  rightMeasuredRpm, yawRate);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer == &htim2)
  {
    ++controlTicks;
    /* Fast: no line; medium: stopped; slow: running; off: control fault. */
    if (robotStatus == ROBOT_STATUS_ERROR)
    {
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
      ledTicks = 0U;
    }
    else if (robotStatus == ROBOT_STATUS_NO_LINE ||
             robotStatus == ROBOT_STATUS_RUNNING ||
             robotStatus == ROBOT_STATUS_STOPPED)
    {
      uint8_t halfPeriodTicks = robotStatus == ROBOT_STATUS_NO_LINE ? 10U :
                                robotStatus == ROBOT_STATUS_STOPPED ? 25U : 50U;
      if (++ledTicks >= halfPeriodTicks)
      {
        ledTicks = 0U;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      }
    }
  }
}
