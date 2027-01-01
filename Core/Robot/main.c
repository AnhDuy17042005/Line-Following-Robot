#include "main.h"
#include "robot.h"
#include "robot_internal.h"
#include "color_sensor.h"
#include "calibration.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* FILE READING ORDER:
 * 1. General line following: ADC -> e2 -> Lyapunov -> PI -> PWM.
 * 2. Calibration. 3. RUN_TO_LOAD/STOP_LOAD. 4. READ_COLOR.
 * 5. RUN_TO_FORK. 6. FORK. 7. RUN_TO_END/white pause.
 * 8. Robot_Init/Robot_Task: execution order. 9. UART/logging/interrupts.
 *
 * Functions are arranged for readability; Robot_Task defines the actual call order.
 * Fresh calibration requires a power cycle; the end-of-line pause resumes when line is found.
 */

#define MOTOR_MAX_RPM 333.0f
#define PI_F 3.14159265f
#define STARTUP_SPEED_MPS 0.10f
#define STARTUP_RAMP_DURATION_S 1.0f
/* At startup, steer directly from e2 until the robot is close to the line center. */
#define STARTUP_ACQUIRE_FULL_YAW_M 0.015f
#define STARTUP_ACQUIRE_CENTER_M 0.005f
#define STARTUP_ACQUIRE_CENTER_TICKS 2U
#define STARTUP_ACQUIRE_SETTLED_YAW_RAD_S 0.35f

#define LOAD_BLACK_SIGNAL_MIN 0.50f
#define LOAD_BLACK_CONFIRM_TICKS 1U
#define END_WHITE_CONFIRM_TICKS 1U
#define END_WHITE_SIGNAL_MAX 0.20f

#define LOAD_MIN_SETTLE_MS 150U
#define LOAD_STABLE_TICKS 10U

#define COLOR_INIT_RETRY_MS 1000U
#define COLOR_SAMPLE_INTERVAL_MS 120U
#define COLOR_CONFIRM_SAMPLES 10U
#define COLOR_READ_TIMEOUT_MS 20000U

#define STATUS_HEARTBEAT_MS 1000U
#define UART_LOG_INTERVAL_MS 100U
#define UART_QUEUE_SIZE 512U
#define UART_TX_CHUNK_SIZE 32U

extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart3;

typedef enum
{
  ROBOT_STATUS_INIT,
  ROBOT_STATUS_NO_LINE,
  ROBOT_STATUS_RUNNING,
  ROBOT_STATUS_STOPPED
} RobotStatus;

typedef enum
{
  RUN_TO_LOAD,                                  // Follow the line to loading; acquire the line and ramp speed at startup.
  STOP_LOAD,                                    // Stop at loading, wait for the wheels to settle, and initialize the color sensor.
  READ_COLOR,                                   // Confirm 10 consecutive RED/BLUE readings with the motors stopped.
  RUN_TO_FORK,                                  // Cargo color is confirmed; follow with all five sensors until a fork is detected.
  FORK,                                         // Follow the selected branch with its sensor pair: RED left, BLUE right.
  RUN_TO_END                                    // Return to all five sensors; pause when all five detect white.
} RobotPhase;

typedef struct
{
  RobotPhase phase;                             // The mission phase selects the handling path in Robot_Task.
  ColorSensorColor cargoColor;                  // Confirmed cargo color for branch selection, rather than a single reading.
  ColorSensorColor candidateColor;
  uint8_t colorStreak;
  uint8_t stoppedTicks;
  uint32_t phaseStartedMs;
  uint32_t lastColorSampleMs;
  uint32_t lastColorInitMs;
  ColorSensorSample lastColorSample;
  bool colorSampleValid;
  bool colorTimedOut;                          // Latch motion off after timeout; power cycle at the start to restart.
  uint8_t endWhiteTicks;
  uint8_t loadBlackTicks;
  bool distanceStarted;
  bool whitePaused;                             // Pause flag set when all five sensors detect white.
  float startupRampElapsedS;
  bool startupAcquisitionChecked;
  bool startupAcquisitionActive;
  uint8_t startupCenteredTicks;
} RobotProcess;

static volatile uint32_t controlTicks;
static uint32_t processedTicks;
static uint32_t lastControlMs;
static uint32_t lastLogMs;
static uint32_t lastWarningMs;
static bool warningReported;
static volatile RobotStatus robotStatus;
static uint8_t ledTicks;
static RobotProcess process;
static bool calibrationMode;
static bool calibrationReported;
static bool bufferedUart;
static char uartQueue[UART_QUEUE_SIZE];
static uint16_t uartHead;
static uint16_t uartTail;
static uint16_t uartCount;

/* Data for one control cycle: every step uses the same ADC batch and RPM measurement.
 * Not retained across cycles; persistent state belongs to process and the modules.
 */
typedef struct
{
  uint16_t lineValues[LINE_SENSOR_COUNT];
  uint32_t lineSums[LINE_SENSOR_COUNT];
  float errorMeters;
  float leftMeasuredRpm;
  float rightMeasuredRpm;
  float leftDutyPercent;
  float rightDutyPercent;
  float periodSeconds;
  bool selectedSideSeen;
  bool branchAcquired;
  bool estimatorSampleValid;
} RobotControlCycle;

/* Forward declarations keep the main algorithms first; see Robot_Task for execution order.
 * Steps taking RobotControlCycle return true to continue, false to finish this cycle.
 * Robot_InitCalibration returns true when references load, false to remain stopped for calibration.
 */
static bool Robot_ReadLineAdc(RobotControlCycle *cycle);
static bool Robot_CalculateLineError(RobotControlCycle *cycle);
static void Robot_FollowLine(RobotControlCycle *cycle);
static bool Robot_AllocateWheelRpm(float baseSpeed, float *yawRate,
                                   float *leftSetRpm, float *rightSetRpm);
static bool Robot_InitCalibration(void);
static void Robot_CalibrationTask(void);
static bool Robot_RunToLoadTask(RobotControlCycle *cycle);
static void Robot_UpdateStartup(RobotControlCycle *cycle);
static float Robot_StartupSpeedMps(float elapsedSeconds);
static float Robot_StartupAcquireYaw(float errorMeters, float baseSpeed);
static bool Robot_LoadZoneConfirmed(const uint16_t values[LINE_SENSOR_COUNT]);
static void Robot_StopLoadTask(float leftRpm, float rightRpm);
static void Robot_ReadColorTask(void);
static bool Robot_RunToForkTask(RobotControlCycle *cycle);
static bool Robot_ForkTask(RobotControlCycle *cycle);
static float Robot_RunToEndYaw(const RobotControlCycle *cycle, float baseSpeed);
static bool Robot_CheckWhitePause(RobotControlCycle *cycle);
static bool Robot_AllSensorsWhite(const uint16_t values[LINE_SENSOR_COUNT]);
static void Robot_Print(const char *message);
static void Robot_ServiceUart(void);
static const char *Robot_PhaseName(RobotPhase phase);
static void Robot_EnterPhase(RobotPhase phase);
static const char *Robot_ColorName(ColorSensorColor color);
static void Robot_PrintLogHeader(void);
static int Robot_LogScaled(float value, float scale);
static void Robot_LogRadians(char output[12], float value);
static void Robot_LogStatus(const char *state,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float errorMeters, bool errorValid,
                            float leftMeasuredRpm, float rightMeasuredRpm);
static void Robot_LogStoppedLine(const char *state,
                                 uint16_t values[LINE_SENSOR_COUNT],
                                 uint32_t sums[LINE_SENSOR_COUNT],
                                 float leftRpm, float rightRpm);
static void Robot_HoldDrive(const char *reason,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float leftRpm, float rightRpm);

/* ==================== 1. LINE FOLLOWING: ADC -> e2 -> LYAPUNOV -> RPM TARGET -> PI -> PWM ==================== */

static bool Robot_ReadLineAdc(RobotControlCycle *cycle)
{
  /* ----- Moving phases: read five sensors; values are means, sums are used for e2 ----- */
  if (!LineSensor_ReadWithSums(cycle->lineValues, cycle->lineSums))
  {
    Robot_HoldDrive("ADC READ FAIL", NULL, cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return false;
  }
  return true;
}

static bool Robot_CalculateLineError(RobotControlCycle *cycle)
{
  if (!isfinite(cycle->leftMeasuredRpm) || !isfinite(cycle->rightMeasuredRpm))
  {
    Robot_HoldDrive("INVALID WHEEL SPEED", cycle->lineValues,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return false;
  }

  /* ----- Select the e2 measurement for the current phase ----- */
  cycle->selectedSideSeen = false;
  cycle->branchAcquired = false;                // T3 >= 0.35 and both opposite sensors < 0.20.
  cycle->estimatorSampleValid = true;           // False when e2=0 is a synthetic sample while waiting for the T3 handoff.

  /* FORK: use only the selected side pair, with zero shifted to inner sensor T4/T2.
   * Other moving phases: use all five sensors, with zero at the center of T3.
   */
  bool lineValid = process.phase == FORK
      ? ForkNavigation_Calculate(
            cycle->lineValues,
            process.cargoColor == COLOR_SENSOR_RED,
            &cycle->errorMeters,
            &cycle->selectedSideSeen,
            &cycle->branchAcquired,
            &cycle->estimatorSampleValid)
      : LineError_CalculateSums(cycle->lineSums, &cycle->errorMeters);

  if (!lineValid)
  {
    Robot_HoldDrive(
        process.phase == FORK ? "FORK LINE LOST" : "NO LINE",
        cycle->lineValues,
        cycle->leftMeasuredRpm,
        cycle->rightMeasuredRpm);
    return false;
  }
  return true;
}

static void Robot_FollowLine(RobotControlCycle *cycle)
{
  /* ----- Select forward speed: smooth startup ramp, then cruise speed in subsequent phases ----- */
  float baseSpeed = process.phase == RUN_TO_LOAD ?
                    Robot_StartupSpeedMps(process.startupRampElapsedS) :
                    ROBOT_CRUISE_SPEED_MPS;
  if (process.phase == FORK)
  {
    baseSpeed = ForkNavigation_SpeedMps();
  }
  if (!isfinite(cycle->errorMeters))
  {
    Robot_HoldDrive("INVALID LINE ERROR", cycle->lineValues,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return;
  }
  /* ----- Select the yaw-rate calculation for the phase -----
   * FORK: Lyapunov with a fixed turning reference and e2 from the side pair.
   * RUN_TO_END: five-sensor e2; transition the reference, then use the normal estimate.
   * RUN_TO_LOAD during acquisition: steer directly from e2.
   * Otherwise: normal Lyapunov line following.
   * CalculateLineError, UpdateYaw, and RunToEndYaw all use RED=true for left turns.
   */
  float yawRate = process.phase == FORK ?
                  ForkNavigation_UpdateYaw(cycle->errorMeters, cycle->estimatorSampleValid,
                                           process.cargoColor == COLOR_SENSOR_RED,
                                           cycle->leftMeasuredRpm, cycle->rightMeasuredRpm,
                                           cycle->periodSeconds) :
                  process.phase == RUN_TO_END ?
                  Robot_RunToEndYaw(cycle, baseSpeed) :
                  process.phase == RUN_TO_LOAD && process.startupAcquisitionActive ?
                  Robot_StartupAcquireYaw(cycle->errorMeters, baseSpeed) :
                  LineLyapunov_Update(cycle->errorMeters, baseSpeed,
                                      cycle->leftMeasuredRpm, cycle->rightMeasuredRpm,
                                      cycle->periodSeconds);
  if (!isfinite(yawRate))
  {
    Robot_HoldDrive("INVALID LYAPUNOV OUTPUT", cycle->lineValues,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return;
  }
  /* ----- Convert forward speed/yaw rate into wheel RPM targets, respecting motor limits ----- */
  float leftSetRpm;
  float rightSetRpm;
  if (!Robot_AllocateWheelRpm(baseSpeed, &yawRate, &leftSetRpm, &rightSetRpm))
  {
    Robot_HoldDrive("INFEASIBLE WHEEL COMMAND", cycle->lineValues,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return;
  }

  /* ----- Speed PI: compare target and encoder RPM to calculate each wheel's 0..100% duty ----- */
  SpeedPi_Update(leftSetRpm, rightSetRpm,
                 cycle->leftMeasuredRpm, cycle->rightMeasuredRpm, cycle->periodSeconds,
                 &cycle->leftDutyPercent, &cycle->rightDutyPercent);
  if (!isfinite(cycle->leftDutyPercent) || !isfinite(cycle->rightDutyPercent) ||
      cycle->leftDutyPercent < 0.0f || cycle->leftDutyPercent > 100.0f ||
      cycle->rightDutyPercent < 0.0f || cycle->rightDutyPercent > 100.0f)
  {
    SpeedPi_Reset();
    Robot_HoldDrive("INVALID PI OUTPUT", cycle->lineValues,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return;
  }
  /* ----- Apply PWM to the driver, advance the speed ramp, and log state ----- */
  Motor_SetDuty(cycle->leftDutyPercent, cycle->rightDutyPercent);
  /* B5. Advance the ramp only after a valid PWM command; waiting/error paths do not advance it. */
  if (process.phase == RUN_TO_LOAD)
  {
    process.startupRampElapsedS = fminf(
        STARTUP_RAMP_DURATION_S,
        process.startupRampElapsedS + cycle->periodSeconds);
  }
  robotStatus = ROBOT_STATUS_RUNNING;
  Robot_LogStatus(Robot_PhaseName(process.phase), cycle->lineValues, cycle->errorMeters,
                  cycle->estimatorSampleValid, cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
}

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

  /* Remove only floating-point rounding errors at already-clamped boundaries. */
  *leftSetRpm = fminf(MOTOR_MAX_RPM, fmaxf(0.0f, leftSpeed * rpmPerMeterPerSecond));
  *rightSetRpm = fminf(MOTOR_MAX_RPM, fmaxf(0.0f, rightSpeed * rpmPerMeterPerSecond));
  return true;
}

/* ==================== 2. CALIBRATION: LOAD REFERENCES OR MEASURE WHITE/BLACK ==================== */

static bool Robot_InitCalibration(void)
{
  /* ----- Try loading white/black references: calibrationMode=true requires new measurements ----- */
  calibrationMode = !Calibration_Init();
  calibrationReported = false;
  if (calibrationMode)
  {
    Motor_Stop();
    Robot_Print("LINE CAL: TWO SURFACES; KEEP STILL ~10 S EACH; FOLLOW CAL WHITE/BLACK\r\n");
    return false;                               // Calibration required: Robot_Init stays stopped, without starting TIM2 or RUN_TO_LOAD.
  }
  return true;
}

static void Robot_CalibrationTask(void)
{
  /* ----- Collect WHITE -> BLACK in calibration.c and save the references to Flash ----- */
  CalibrationStatus result = Calibration_Task();
  if (result != CALIBRATION_IN_PROGRESS && !calibrationReported)
  {
    calibrationReported = true;
    Robot_Print(result == CALIBRATION_SAVED ?
                "LINE CAL SAVED; POWER OFF CONTROL, PLACE AT START, POWER ON\r\n" :
                "LINE CAL FAILED; CHECK ALL 5 SENSORS, THEN PRESS RESET\r\n");
  }
  // Remain here even after SAVED; power cycle the controller to load references and run.
}

/* ==================== 3. RUN_TO_LOAD: STARTUP, LINE ACQUISITION, AND LOADING STOP ==================== */

static bool Robot_RunToLoadTask(RobotControlCycle *cycle)
{
  /* ----- RUN_TO_LOAD: detect the loading marker -> stop motors -> enter STOP_LOAD ----- */
  // Only RUN_TO_LOAD can start loading; later phases do not recognize this marker again.
  if (process.phase == RUN_TO_LOAD && Robot_LoadZoneConfirmed(cycle->lineValues))
  {
    Motor_Stop();
    LineLyapunov_Reset();
    LineError_ResetFilter();
    SpeedPi_Reset();
    process.stoppedTicks = 0U;
    process.lastColorInitMs = HAL_GetTick() - COLOR_INIT_RETRY_MS;
    robotStatus = ROBOT_STATUS_STOPPED;
    Robot_EnterPhase(STOP_LOAD);                // RUN_TO_LOAD -> STOP_LOAD; the next call waits for the wheels to settle.
    lastLogMs = HAL_GetTick() - UART_LOG_INTERVAL_MS;
    bool lineValid = LineError_CalculateSums(cycle->lineSums, &cycle->errorMeters);
    Robot_LogStatus("STOP_LOAD", cycle->lineValues, cycle->errorMeters, lineValid,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return false;
  }
  return true;
}

static void Robot_UpdateStartup(RobotControlCycle *cycle)
{
  /* ----- First valid line: reset encoder travel to monitor distance ----- */
  if (!process.distanceStarted)
  {
    /* The first valid line marks the start of distance monitoring/logging. */
    Motor_ResetDistance();                      // Measure travel from the first valid line position.
    process.distanceStarted = true;
  }

  /* ----- Startup only: acquire the line directly from e2 before handing over to Lyapunov ----- */
  if (process.phase == RUN_TO_LOAD && !process.startupAcquisitionChecked)
  {
    process.startupAcquisitionChecked = true;
    process.startupAcquisitionActive = true;
    process.startupCenteredTicks = 0U;
    LineLyapunov_Reset();
    Robot_Print("STARTUP LINE ACQUIRE\r\n");
  }

  /* ----- STARTUP ACQUISITION: steer directly until near center and turning slowly enough -----
   * Require |e2| <= 5 mm and |encoder yaw| <= 0.35 rad/s for 2 consecutive samples,
   * and completion of the 1 s speed ramp, before handing over to Lyapunov.
   */
  if (process.phase == RUN_TO_LOAD && process.startupAcquisitionActive)
  {
    const float rpmToMetersPerSecond = PI_F * WHEEL_DIAMETER_M / 60.0f;
    float measuredYaw = (cycle->rightMeasuredRpm - cycle->leftMeasuredRpm) *
                        rpmToMetersPerSecond / WHEEL_SPACING_M;
    /* e2 can cross zero while the body is still turning quickly. Hand over only
       when both position and encoder yaw are close to settled. */
    if (fabsf(cycle->errorMeters) <= STARTUP_ACQUIRE_CENTER_M &&
        fabsf(measuredYaw) <= STARTUP_ACQUIRE_SETTLED_YAW_RAD_S)
    {
      if (process.startupCenteredTicks < STARTUP_ACQUIRE_CENTER_TICKS)
      {
        ++process.startupCenteredTicks;
      }
    }
    else
    {
      process.startupCenteredTicks = 0U;
    }
    if (process.startupRampElapsedS >= STARTUP_RAMP_DURATION_S &&
        process.startupCenteredTicks >= STARTUP_ACQUIRE_CENTER_TICKS)
    {
      process.startupAcquisitionActive = false;
      LineLyapunov_Reset();
      Robot_Print("STARTUP LINE TRACK\r\n");
    }
  }

}

static float Robot_StartupSpeedMps(float elapsedSeconds)
{
  float progress = fminf(1.0f, fmaxf(0.0f,
                                    elapsedSeconds / STARTUP_RAMP_DURATION_S));
  float smooth = progress * progress * (3.0f - 2.0f * progress);
  return STARTUP_SPEED_MPS +
         (ROBOT_CRUISE_SPEED_MPS - STARTUP_SPEED_MPS) * smooth;
}

static float Robot_StartupAcquireYaw(float errorMeters, float baseSpeed)
{
  float magnitude = fminf(1.0f, fabsf(errorMeters) /
                                 STARTUP_ACQUIRE_FULL_YAW_M);
  float steering = copysignf(magnitude * magnitude, errorMeters);
  return 2.0f * baseSpeed / WHEEL_SPACING_M * steering;
}

static bool Robot_LoadZoneConfirmed(const uint16_t values[LINE_SENSOR_COUNT])
{
  float signals[LINE_SENSOR_COUNT];
  if (!LineError_GetSignals(values, signals) ||
      signals[1] < LOAD_BLACK_SIGNAL_MIN ||
      signals[2] < LOAD_BLACK_SIGNAL_MIN ||
      signals[3] < LOAD_BLACK_SIGNAL_MIN)
  {
    process.loadBlackTicks = 0U;
    return false;
  }
  /* Count consecutive matching samples; LOAD_BLACK_CONFIRM_TICKS=1 currently accepts one sample. */
  if (process.loadBlackTicks < LOAD_BLACK_CONFIRM_TICKS)
  {
    ++process.loadBlackTicks;
  }
  return process.loadBlackTicks >= LOAD_BLACK_CONFIRM_TICKS;
}

static void Robot_StopLoadTask(float leftRpm, float rightRpm)
{
  /* ----- C1. Stay stopped at loading; encoder RPM must show both wheels nearly stationary ----- */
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

  /* ----- C2. Require 10 stable samples and at least 150 ms stopped ----- */
  if (process.stoppedTicks < LOAD_STABLE_TICKS ||
      HAL_GetTick() - process.phaseStartedMs < LOAD_MIN_SETTLE_MS)
  {
    return;
  }

  /* ----- C3. Initialize the color sensor when due; on failure, remain stopped and retry ----- */
  if (HAL_GetTick() - process.lastColorInitMs < COLOR_INIT_RETRY_MS)
  {
    return;
  }
  process.lastColorInitMs = HAL_GetTick();

  char message[64];
  Robot_Print("LOAD STOP; WAIT COLOR SENSOR\r\n");

  ColorSensorStatus result = ColorSensor_Init(NULL);
  if (result != COLOR_SENSOR_OK)
  {
    (void)snprintf(message, sizeof(message),
                   "COLOR INIT FAIL status=%d\r\n", (int)result);
    Robot_Print(message); /* Stay stopped at loading and retry automatically; do not latch this failure. */
    return;
  }
  /* ----- C4. Sensor ready: permit an immediate reading on the next READ_COLOR service ----- */
  process.lastColorSampleMs = HAL_GetTick() - COLOR_SAMPLE_INTERVAL_MS;
  Robot_EnterPhase(READ_COLOR);                 // STOP_LOAD -> READ_COLOR; motors remain stopped.
}

/* ==================== 4. READ_COLOR: REMAIN STOPPED, CONFIRM COLOR, THEN RESUME ==================== */

static void Robot_ReadColorTask(void)
{
  uint32_t nowMs = HAL_GetTick();
  if (process.colorTimedOut)
  {
    return;
  }
  /* Measure from entry into READ_COLOR; NONE/read errors do not restart the deadline.
   * After timeout, latch the stop until restart, even if the color becomes valid again.
   */
  if (nowMs - process.phaseStartedMs >= COLOR_READ_TIMEOUT_MS)
  {
    Motor_Stop();
    SpeedPi_Reset();
    LineLyapunov_Reset();
    ForkNavigation_Reset();
    process.candidateColor = COLOR_SENSOR_NONE;
    process.colorStreak = 0U;
    process.colorTimedOut = true;
    robotStatus = ROBOT_STATUS_STOPPED;
    Robot_Print("COLOR TIMEOUT 20S; MOVE ROBOT TO START; POWER CYCLE CONTROL TO RESTART\r\n");
    return;
  }
  /* ----- D1. Wait until 120 ms has elapsed; motors remain stopped from loading ----- */
  if (nowMs - process.lastColorSampleMs < COLOR_SAMPLE_INTERVAL_MS)
  {
    return;
  }
  process.lastColorSampleMs = nowMs;

  /* ----- D2. Read a valid RGBC sample; wait if not ready, reset the streak on read error ----- */
  ColorSensorSample sample;
  ColorSensorStatus result = ColorSensor_Read(&sample);
  if (result == COLOR_SENSOR_NOT_READY)
  {
    return; /* No new conversion result; do not count the same sample twice. */
  }
  if (result != COLOR_SENSOR_OK)
  {
    process.candidateColor = COLOR_SENSOR_NONE;
    process.colorStreak = 0U;
    process.colorSampleValid = false;
    char message[64];
    (void)snprintf(message, sizeof(message),
                   "COLOR READ ERROR status=%d; streak reset\r\n", (int)result);
    Robot_Print(message);
    return;
  }

  process.lastColorSample = sample;
  process.colorSampleValid = true;
  /* ----- D3. Classify RED/BLUE/NONE and update the confirmation streak ----- */
  ColorSensorColor color = ColorSensor_Detect(&sample);
  /* ----- Unrecognized color resets the streak ----- */
  if (color == COLOR_SENSOR_NONE)
  {
    process.candidateColor = COLOR_SENSOR_NONE;
    process.colorStreak = 0U;                   // NONE interrupts the color streak; confirmation must start again.
    char message[128];
    (void)snprintf(message, sizeof(message),
                   "COLOR DETECT ERROR: NOT RED/BLUE; R=%u G=%u B=%u CLEAR=%u; RETRY\r\n",
                   (unsigned)sample.red, (unsigned)sample.green,
                   (unsigned)sample.blue, (unsigned)sample.clear);
    Robot_Print(message);
    return;                                    // Stay in READ_COLOR and retry at the next scheduled reading.
  }
  /* ----- The same candidate color increments the streak ----- */
  if (color == process.candidateColor)
  {
    ++process.colorStreak;                      // Same candidate: accept one more confirming sample.
  }
  /* ----- A different color starts a new streak ----- */
  else
  {
    process.candidateColor = color;
    process.colorStreak = 1U;                   // New color: start a streak with its first sample.
  }

  /* ----- D4. After 10 matching samples, save the cargo color and prepare to approach the fork ----- */
  if (process.colorStreak >= COLOR_CONFIRM_SAMPLES)
  {
    process.cargoColor = color;
    Robot_Print(color == COLOR_SENSOR_RED ? "CARGO RED\r\n" :
                "CARGO BLUE\r\n");
    /* Restart the controllers after the deliberate stop for color reading. */
    LineLyapunov_Reset();
    LineError_ResetFilter();
    SpeedPi_Reset();
    ForkNavigation_Reset();
    Robot_EnterPhase(RUN_TO_FORK);              // READ_COLOR -> RUN_TO_FORK; this function does not output PWM yet.
    processedTicks = controlTicks;              // Discard ticks accumulated while reading color; wait for a new moving cycle.
    lastControlMs = HAL_GetTick();
    Robot_Print("RESUME LINE FOLLOWING; CARGO SAVED\r\n");
  }
}

/* ==================== 5. RUN_TO_FORK: DETECT THE FORK AND SELECT DIRECTION BY COLOR ==================== */

static bool Robot_RunToForkTask(RobotControlCycle *cycle)
{
  /* ----- RUN_TO_FORK: both sides >= 0.35 and T3 <= 0.20 -> enter FORK -----
   * Require valid cargoColor. Begin/Reset clear history before branch tracking.
   * Current mapping: RED turns left; BLUE turns right.
   */
  if (process.phase == RUN_TO_FORK)
  {
    if (ForkNavigation_PatternConfirmed(cycle->lineValues))
    {
      if (process.cargoColor != COLOR_SENSOR_RED &&
          process.cargoColor != COLOR_SENSOR_BLUE)
      {
        Robot_HoldDrive("FORK COLOR MISSING", cycle->lineValues,
                        cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
        return false;
      }
      ForkNavigation_Begin();
      LineLyapunov_Reset();
      Robot_EnterPhase(FORK);                   // RUN_TO_FORK -> FORK; the next steps use e2 from the side pair.
      Robot_Print(process.cargoColor == COLOR_SENSOR_RED ?
                  "FORK SELECT RED LEFT\r\n" : "FORK SELECT BLUE RIGHT\r\n");
    }
  }
  return true;
}

/* ==================== 6. FORK: CONFIRM BRANCH CAPTURE AND HAND OVER TO FIVE SENSORS ==================== */

static bool Robot_ForkTask(RobotControlCycle *cycle)
{
  /* ----- FORK: selected side seen and 3 consecutive T3/opposite-side matches -> exit capture ----- */
  if (process.phase == FORK)
  {
    if (ForkNavigation_AdvanceAcquisition(
            cycle->selectedSideSeen,
            cycle->branchAcquired))
    {
      /* Branch acquired: return to measuring the line with all five sensors. */
      if (!LineError_CalculateSums(cycle->lineSums, &cycle->errorMeters))
      {
        Robot_HoldDrive(
            "FORK EXIT LINE LOST",
            cycle->lineValues,
            cycle->leftMeasuredRpm,
            cycle->rightMeasuredRpm);
        return false;
      }

      /*
       * Changing from an offset side-pair error to the array-center error
       * requires resetting the estimator history.
       */
      LineLyapunov_Reset();
      ForkNavigation_BeginExit();               // Prepare the reference transition when returning to all five sensors.

      Robot_EnterPhase(RUN_TO_END);
      Robot_Print("FORK BRANCH ACQUIRED; FOLLOW LINE\r\n");

      cycle->estimatorSampleValid = true;
    }
  }
  return true;
}

/* ==================== 7. RUN_TO_END AND WHITE PAUSE: FIVE-SENSOR TRACKING, STOP/RESUME ==================== */

static float Robot_RunToEndYaw(const RobotControlCycle *cycle, float baseSpeed)
{
  return ForkNavigation_UpdateExitYaw(
      cycle->errorMeters, process.cargoColor == COLOR_SENSOR_RED,
      baseSpeed, cycle->leftMeasuredRpm, cycle->rightMeasuredRpm,
      cycle->periodSeconds);
}

static bool Robot_CheckWhitePause(RobotControlCycle *cycle)
{
  /* ----- All five sensors white: pause if travel has begun, then keep waiting for line ----- */
  /* The white pause is temporary in every moving phase. Preserve the mission phase
     and scan ADC each tick to resume automatically when a valid line appears. */

  /* ----- G. END OF LINE: RUN_TO_END uses this shared white-pause handler -----
   * There is no destination-distance condition or separate FINISHED state.
   * The same handler applies to complete line loss in other moving phases, preserving phase and scanning.
   * END_WHITE_CONFIRM_TICKS=1 currently stops after one white sample once travel has begun.
   */
  if (Robot_AllSensorsWhite(cycle->lineValues))
  {
    process.loadBlackTicks = 0U;
    if (process.endWhiteTicks < END_WHITE_CONFIRM_TICKS)
    {
      ++process.endWhiteTicks;
    }
    LineLyapunov_Reset();
    LineError_ResetFilter();
    /* A sample with all five sensors white also breaks the T3 branch-confirmation streak. */
    ForkNavigation_InvalidateSample();
    if (process.distanceStarted && !process.whitePaused &&
        process.endWhiteTicks >= END_WHITE_CONFIRM_TICKS)
    {
      Motor_Stop();
      SpeedPi_Reset();
      ForkNavigation_Reset();
      process.whitePaused = true;
      if (process.phase == RUN_TO_LOAD)
      {
        process.startupRampElapsedS = 0.0f;
        process.startupAcquisitionChecked = false;
        // Line lost during startup: restart initial line acquisition when it returns.
        process.startupAcquisitionActive = false;
        process.startupCenteredTicks = 0U;
      }
      robotStatus = ROBOT_STATUS_STOPPED;
      Robot_Print("WHITE PAUSE 5/5; WAITING FOR LINE\r\n");
    }
    Robot_LogStatus(Robot_PhaseName(process.phase), cycle->lineValues, 0.0f, false,
                    cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return false;
  }
  process.endWhiteTicks = 0U;

  /* ----- Valid line during white pause: reset control and permit motion again -----
   * If paused in FORK, go directly to RUN_TO_END and use all five sensors.
   */
  if (process.whitePaused)
  {
    if (!LineError_CalculateSums(cycle->lineSums, &cycle->errorMeters) ||
        !isfinite(cycle->leftMeasuredRpm) || !isfinite(cycle->rightMeasuredRpm))
    {
      Robot_HoldDrive("WAIT VALID LINE", cycle->lineValues,
                      cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
      return false;
    }
    LineLyapunov_Reset();
    SpeedPi_Reset();
    ForkNavigation_Reset();
    process.whitePaused = false;
    /* After complete line loss in a branch, restart tracking with all five sensors;
       do not carry the side-pair offset or old turning reference into the new line. */
    if (process.phase == FORK)
    {
      Robot_EnterPhase(RUN_TO_END);             // FORK -> RUN_TO_END; no longer wait for another fork pattern.
    }
    Robot_Print("LINE REACQUIRED; RESUME ALL 5 SENSORS\r\n");
  }
  return true;
}

static bool Robot_AllSensorsWhite(const uint16_t values[LINE_SENSOR_COUNT])
{
  if (LineError_HasPartialLine(values))
  {
    return false;
  }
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

/* ==================== 8. ENTRY POINTS: INITIALIZATION AND PER-CYCLE CALL ORDER ==================== */

bool Robot_Init(void)
{
  /* ----- A1. Clear mission state, previous cargo color, and controller histories ----- */
  bufferedUart = false;
  uartHead = uartTail = uartCount = 0U;
  memset(&process, 0, sizeof(process));
  process.cargoColor = COLOR_SENSOR_NONE;
  process.candidateColor = COLOR_SENSOR_NONE;
  controlTicks = 0U;
  processedTicks = 0U;
  lastWarningMs = 0U;
  warningReported = false;
  robotStatus = ROBOT_STATUS_INIT;
  ledTicks = 0U;
  ForkNavigation_Reset();
  LineLyapunov_Reset();
  LineError_ResetFilter();
  SpeedPi_Reset();
  Robot_Print("ROBOT INIT\r\n");

  /* ----- A2. Start encoders/PWM and calibrate the ADC hardware; do not run on failure ----- */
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
  if (!Robot_InitCalibration())
  {
    return true;                                // Calibration mode entered; the journey has not started.
  }
  Robot_Print("LINE CAL: LOADED FROM FLASH; ROBOT READY\r\n");
  Robot_PrintLogHeader();
  /* ----- B1. References loaded: start by searching/following the line to loading ----- */
  Robot_EnterPhase(RUN_TO_LOAD);
  /* ----- B2. Start the 10 ms control schedule; Task waits for line before commanding motion ----- */
  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
    Motor_Stop();
    Robot_Print("TIM2 START FAIL\r\n");
    return false;
  }
  lastControlMs = HAL_GetTick();
  lastLogMs = lastControlMs;
  robotStatus = ROBOT_STATUS_NO_LINE;
  bufferedUart = true;
  return true;
}

void Robot_Task(void)
{
  Robot_ServiceUart();

  /* Calibration is a separate mode: always return here, even after a successful save. */
  if (calibrationMode)
  {
    Robot_CalibrationTask();
    return;
  }

  RobotControlCycle cycleData;
  RobotControlCycle *cycle = &cycleData;
  /* ----- Handle only valid mission phases ----- */
  if (process.phase != RUN_TO_LOAD && process.phase != STOP_LOAD &&
      process.phase != READ_COLOR &&
      process.phase != RUN_TO_FORK && process.phase != FORK &&
      process.phase != RUN_TO_END)
  {
    return;
  }

  /* ----- Wait for a new TIM2 tick; READ_COLOR also has its own service schedule ----- */
  uint32_t currentTicks = controlTicks;
  if (currentTicks == processedTicks)
  {
    if (process.phase == READ_COLOR)
    {
      Robot_ReadColorTask();
      return;
    }
    if (HAL_GetTick() - lastControlMs >= 100U)
    {
      Robot_HoldDrive("NO TIM2 TICK", NULL, NAN, NAN);
    }
    return;
  }
  lastControlMs = HAL_GetTick();

  /* ----- Compute dt from elapsed ticks; measure encoder RPM for this cycle ----- */
  uint32_t elapsedTicks = currentTicks - processedTicks;
  processedTicks = currentTicks;

  /* ----- Compute the control-cycle duration ----- */
  cycle->periodSeconds = CONTROL_PERIOD_S * (float)elapsedTicks;

  if (!isfinite(cycle->periodSeconds) || cycle->periodSeconds <= 0.0f)
  {
    Robot_HoldDrive("INVALID CONTROL PERIOD", NULL, NAN, NAN);
    return;
  }

  /* ----- Read encoder RPM; Motor_ReadSpeed uses the actual elapsed dt ----- */
  Motor_ReadSpeed(cycle->periodSeconds, &cycle->leftMeasuredRpm, &cycle->rightMeasuredRpm);

  /* Color-sensor initialization/integration and I2C can span multiple timer ticks.
     Motors are stopped in READ_COLOR; use actual elapsed time to calculate RPM. */
  if (elapsedTicks != 1U && process.phase != READ_COLOR)
  {
    LineLyapunov_Reset();
    LineError_ResetFilter();
    ForkNavigation_InvalidateSample();
    process.endWhiteTicks = 0U;
    process.loadBlackTicks = 0U;
    /* Still read the current sample and use actual elapsed dt for encoders and PI. */
  }

  /* ----- READ_COLOR: read/confirm color while stopped; do not command motion in this call ----- */
  if (process.phase == READ_COLOR)
  {
    Robot_ReadColorTask();
    Robot_LogStoppedLine(Robot_PhaseName(process.phase), cycle->lineValues, cycle->lineSums,
                         cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    if (process.phase != READ_COLOR)
    {
      /* Color confirmed: do not carry the stationary EMA into the next control cycle. */
      LineError_ResetFilter();
    }
    return;
  }

  /* ----- STOP_LOAD: wait for settled wheels, prepare the sensor, then enter READ_COLOR ----- */
  if (process.phase == STOP_LOAD)
  {
    Robot_LogStoppedLine("STOP_LOAD", cycle->lineValues, cycle->lineSums,
                         cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    Robot_StopLoadTask(cycle->leftMeasuredRpm, cycle->rightMeasuredRpm);
    return;
  }

  /* Moving phases: one ADC batch -> mission events -> e2 -> motor control.
   * This order preserves stop priority and same-cycle phase transitions.
   */
  /* 1. Collect one ADC batch; check the white pause before any new motion command. */
  if (!Robot_ReadLineAdc(cycle)) { return; }
  if (!Robot_CheckWhitePause(cycle)) { return; }
  /* 2. Handle loading/fork events before selecting the e2 measurement. */
  if (!Robot_RunToLoadTask(cycle)) { return; }
  if (!Robot_RunToForkTask(cycle)) { return; }
  /* 3. Calculate e2 for the latest phase; return to the five-sensor origin after branch capture. */
  if (!Robot_CalculateLineError(cycle)) { return; }
  if (!Robot_ForkTask(cycle)) { return; }

  /* 4. Start/acquire line if needed, then calculate yaw -> PI -> PWM for this cycle. */
  Robot_UpdateStartup(cycle);
  Robot_FollowLine(cycle);
}

/* ==================== 9. SUPPORT: UART, LOGGING, PHASE CHANGES, AND TIMER INTERRUPTS ==================== */

static void Robot_Print(const char *message)
{
  size_t length = strlen(message);
  if (!bufferedUart)
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 20U);
    return;
  }
  /* Queue the entire message or drop it entirely; never truncate a frame when the FIFO is full. */
  if (length > UART_QUEUE_SIZE - uartCount)
  {
    return;
  }
  for (size_t index = 0U; index < length; ++index)
  {
    uartQueue[uartHead] = message[index];
    uartHead = (uint16_t)((uartHead + 1U) % UART_QUEUE_SIZE);
  }
  uartCount += (uint16_t)length;
}

static void Robot_ServiceUart(void)
{
  if (!bufferedUart || uartCount == 0U)
  {
    return;
  }
  uint16_t length = uartCount < UART_TX_CHUNK_SIZE ? uartCount : UART_TX_CHUNK_SIZE;
  if (length > UART_QUEUE_SIZE - uartTail)
  {
    length = (uint16_t)(UART_QUEUE_SIZE - uartTail);
  }
  /* Send at most 32 bytes per call (~2.8 ms at 115200 baud), then check the control
     tick. Avoid blocking for more than 10 ms while sending a long row. */
  if (HAL_UART_Transmit(&huart3, (uint8_t *)&uartQueue[uartTail], length, 20U) != HAL_OK)
  {
    uartHead = uartTail = uartCount = 0U;
    return;
  }
  uartTail = (uint16_t)((uartTail + length) % UART_QUEUE_SIZE);
  uartCount -= length;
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

static const char *Robot_ColorName(ColorSensorColor color)
{
  return color == COLOR_SENSOR_RED ? "RED" :
         color == COLOR_SENSOR_BLUE ? "BLUE" : "NONE";
}

static void Robot_PrintLogHeader(void)
{
  Robot_Print("           |||          TCRT5000        |||                    ROBOT                   |||   ENCODER    |||             TCS34725\r\n");
  Robot_Print("------------------------------------------------------------------------------------------------------------------------------------------------\r\n");
  Robot_Print("        ms |||   T1   T2   T3   T4   T5 ||| STATE        e2(mm)  e3(rad) omega_R(rad/s) |||  RPM_L  RPM_R |||     R     G     B Clear Color  OK\r\n");
}

static int Robot_LogScaled(float value, float scale)
{
  float scaled = value * scale;
  if (!isfinite(scaled))
  {
    return 0;
  }
  return (int)fminf(9999.0f, fmaxf(-9999.0f, scaled));
}

static void Robot_LogRadians(char output[12], float value)
{
  if (!isfinite(value))
  {
    return; /* Keep the --- placeholder initialized by the caller. */
  }
  int thousandths = Robot_LogScaled(value, 1000.0f);
  unsigned magnitude = (unsigned)(thousandths < 0 ? -thousandths : thousandths);
  (void)snprintf(output, 12U, "%s%u.%03u",
                 thousandths < 0 ? "-" : "+", (magnitude / 1000U) % 10U,
                 magnitude % 1000U);
}

static void Robot_LogStatus(const char *state,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float errorMeters, bool errorValid,
                            float leftMeasuredRpm, float rightMeasuredRpm)
{
  uint32_t nowMs = HAL_GetTick();
  if (nowMs - lastLogMs < UART_LOG_INTERVAL_MS)
  {
    return;
  }
  lastLogMs = nowMs;

  char sensors[30];
  if (values != NULL)
  {
    (void)snprintf(sensors, sizeof(sensors), "%4u %4u %4u %4u %4u",
                   (unsigned)values[0], (unsigned)values[1], (unsigned)values[2],
                   (unsigned)values[3], (unsigned)values[4]);
  }
  else
  {
    (void)snprintf(sensors, sizeof(sensors), " ---  ---  ---  ---  ---");
  }

  char error[16] = "---";
  char heading[12] = "---";
  char omegaRef[12] = "---";
  if (errorValid && isfinite(errorMeters))
  {
    int tenthsMm = Robot_LogScaled(errorMeters, 10000.0f);
    int magnitude = tenthsMm < 0 ? -tenthsMm : tenthsMm;
    (void)snprintf(error, sizeof(error), "%s%d.%d",
                   tenthsMm < 0 ? "-" : "+", magnitude / 10, magnitude % 10);
    /* Read the exact estimator state used in the current control cycle.
       Do not rerun the estimator just to print UART telemetry. */
    Robot_LogRadians(heading, LineLyapunov_GetE3());
    Robot_LogRadians(omegaRef, LineLyapunov_GetOmegaRef());
  }

  char colors[24];
  if (process.colorSampleValid)
  {
    const ColorSensorSample *sample = &process.lastColorSample;
    (void)snprintf(colors, sizeof(colors), "%5u %5u %5u %5u",
                   (unsigned)sample->red, (unsigned)sample->green,
                   (unsigned)sample->blue, (unsigned)sample->clear);
  }
  else
  {
    (void)snprintf(colors, sizeof(colors), "  ---   ---   ---   ---");
  }
  ColorSensorColor color = process.cargoColor != COLOR_SENSOR_NONE ?
                          process.cargoColor : process.candidateColor;
  const char *displayState = process.colorTimedOut ? "COLOR_TMO" :
                            process.whitePaused ? "WHITE_PAUSE" : state;
  char leftRpm[12] = "---";
  char rightRpm[12] = "---";
  if (isfinite(leftMeasuredRpm))
  {
    (void)snprintf(leftRpm, sizeof(leftRpm), "%d", Robot_LogScaled(leftMeasuredRpm, 1.0f));
  }
  if (isfinite(rightMeasuredRpm))
  {
    (void)snprintf(rightRpm, sizeof(rightRpm), "%d", Robot_LogScaled(rightMeasuredRpm, 1.0f));
  }
  char message[176];
  int length = snprintf(message, sizeof(message),
                         "%10lu ||| %s ||| %-11.11s %6s %8s %14s ||| %6s %6s ||| %s %-4s %2u/10\r\n",
                         (unsigned long)nowMs, sensors, displayState, error,
                         heading, omegaRef,
                         leftRpm, rightRpm,
                         colors, Robot_ColorName(color), (unsigned)process.colorStreak);
  if (length > 0 && length < (int)sizeof(message))
  {
    Robot_Print(message);
  }
}

static void Robot_LogStoppedLine(const char *state,
                                 uint16_t values[LINE_SENSOR_COUNT],
                                 uint32_t sums[LINE_SENSOR_COUNT],
                                 float leftRpm, float rightRpm)
{
  bool lineRead = LineSensor_ReadWithSums(values, sums);
  float errorMeters = 0.0f;
  bool lineValid = lineRead && LineError_CalculateSums(sums, &errorMeters);
  if (!lineRead)
  {
    LineError_ResetFilter();
  }
  Robot_LogStatus(state, lineRead ? values : NULL, errorMeters, lineValid,
                  leftRpm, rightRpm);
}

static void Robot_HoldDrive(const char *reason,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float leftRpm, float rightRpm)
{
  LineLyapunov_Reset();
  LineError_ResetFilter();
  ForkNavigation_InvalidateSample();
  process.endWhiteTicks = 0U;
  process.loadBlackTicks = 0U;
  robotStatus = process.whitePaused ? ROBOT_STATUS_STOPPED :
                process.distanceStarted ? ROBOT_STATUS_RUNNING : ROBOT_STATUS_NO_LINE;
  uint32_t nowMs = HAL_GetTick();
  if (!warningReported || nowMs - lastWarningMs >= STATUS_HEARTBEAT_MS)
  {
    char message[80];
    (void)snprintf(message, sizeof(message),
                   "WARN %s; RETRY\r\n", reason);
    Robot_Print(message);
    lastWarningMs = nowMs;
    warningReported = true;
  }
  Robot_LogStatus(process.phase == RUN_TO_LOAD && !process.distanceStarted ?
                  "WAIT_LINE" : Robot_PhaseName(process.phase), values, 0.0f, false,
                  leftRpm, rightRpm);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer == &htim2)
  {
    ++controlTicks;
    /* Fast blinking: waiting for line; medium: paused; slow: moving. */
    if (robotStatus == ROBOT_STATUS_NO_LINE ||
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
