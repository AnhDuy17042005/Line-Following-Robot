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

#define LOAD_BLACK_SIGNAL_MIN 0.50f
#define LOAD_BLACK_CONFIRM_TICKS 3U
#define END_WHITE_CONFIRM_TICKS 5U
#define END_WHITE_SIGNAL_MAX 0.20f

#define LOAD_MIN_SETTLE_MS 150U
#define LOAD_STABLE_TICKS 10U

#define COLOR_INIT_RETRY_MS 1000U
#define COLOR_SAMPLE_INTERVAL_MS 120U
#define COLOR_CONFIRM_SAMPLES 10U

#define STATUS_HEARTBEAT_MS 1000U
#define UART_LOG_INTERVAL_MS 100U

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
  RUN_TO_LOAD,
  STOP_LOAD,
  READ_COLOR,
  RUN_TO_FORK,
  FORK,
  RUN_TO_END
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
  uint32_t lastColorInitMs;
  ColorSensorSample lastColorSample;
  bool colorSampleValid;
  uint8_t endWhiteTicks;
  uint8_t loadBlackTicks;
  bool distanceStarted;
  bool whitePaused;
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
  Robot_Print("           |||          TCRT5000        |||      ROBOT        |||             TCS34725\r\n");
  Robot_Print("-----------------------------------------------------------------------------------------------------\r\n");
  Robot_Print("        ms |||   T1   T2   T3   T4   T5 ||| STATE        e2(mm) |||     R     G     B Clear Color  OK\r\n");
}

/* Chỉ giới hạn phép chuyển đổi dữ liệu chẩn đoán; không đưa giá trị làm tròn vào controller. */
static int Robot_LogScaled(float value, float scale)
{
  float scaled = value * scale;
  if (!isfinite(scaled))
  {
    return 0;
  }
  return (int)fminf(9999.0f, fmaxf(-9999.0f, scaled));
}

/* Một hàng đồng bộ, không dùng printf float hoặc chèn delay vào vòng điều khiển.
   TCS chỉ được đọc ở READ_COLOR; các pha sau hiển thị mẫu màu đã lưu. */
static void Robot_LogStatus(const char *state,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float errorMeters, bool errorValid)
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
  if (errorValid && isfinite(errorMeters))
  {
    int tenthsMm = Robot_LogScaled(errorMeters, 10000.0f);
    int magnitude = tenthsMm < 0 ? -tenthsMm : tenthsMm;
    (void)snprintf(error, sizeof(error), "%s%d.%d",
                   tenthsMm < 0 ? "-" : "+", magnitude / 10, magnitude % 10);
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
  const char *displayState = process.whitePaused ? "WHITE_PAUSE" : state;
  char message[112];
  int length = snprintf(message, sizeof(message),
                         "%10lu ||| %s ||| %-11.11s %6s ||| %s %-4s %2u/10\r\n",
                         (unsigned long)nowMs, sensors, displayState, error,
                         colors, Robot_ColorName(color), (unsigned)process.colorStreak);
  if (length > 0 && length < (int)sizeof(message))
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 20U);
  }
}

/* Không có mẫu hợp lệ thì giữ PWM đang xuất, tiếp tục thử ở chu kỳ sau.
   Không đưa NaN/Inf vào PI hoặc biến tín hiệu thiếu thành sai số line bằng 0. */
static void Robot_HoldDrive(const char *reason,
                            const uint16_t values[LINE_SENSOR_COUNT],
                            float leftRpm, float rightRpm)
{
  LineLyapunov_Reset();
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
  (void)leftRpm;
  (void)rightRpm;
  Robot_LogStatus(process.phase == RUN_TO_LOAD && !process.distanceStarted ?
                  "WAIT_LINE" : Robot_PhaseName(process.phase), values, 0.0f, false);
}

/* Giới hạn yaw trước khi phân bổ vận tốc bánh xe, giữ vận tốc trung bình yêu cầu.
   Base speed vượt giới hạn bánh xe không có nghiệm khả thi: bỏ mẫu lệnh mới. */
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
  /* Chỉ loại bỏ sai số làm tròn floating-point tại các biên đã được giới hạn. */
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
  /* Loại bỏ xung đen 1–2 mẫu; không dùng quãng đường để cho phép nhận vạch. */
  if (process.loadBlackTicks < LOAD_BLACK_CONFIRM_TICKS)
  {
    ++process.loadBlackTicks;
  }
  return process.loadBlackTicks >= LOAD_BLACK_CONFIRM_TICKS;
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
    return; /* Chưa có kết quả chuyển đổi mới; không đếm lại cùng một mẫu. */
  }
  if (result != COLOR_SENSOR_OK)
  {
    process.candidateColor = COLOR_SENSOR_NONE;
    process.colorStreak = 0U;
    process.colorSampleValid = false;
    Robot_Print("COLOR READ ERROR; streak reset\r\n");
    return;
  }

  process.lastColorSample = sample;
  process.colorSampleValid = true;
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

  if (process.colorStreak >= COLOR_CONFIRM_SAMPLES)
  {
    process.cargoColor = color;
    Robot_Print(color == COLOR_SENSOR_RED ? "CARGO RED\r\n" :
                "CARGO BLUE\r\n");
    /* Bắt đầu lại bộ điều khiển sau khi chủ động dừng để đọc màu. */
    LineLyapunov_Reset();
    SpeedPi_Reset();
    ForkNavigation_Reset();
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
    Robot_Print(message); /* Giữ dừng tải hàng, tự thử lại; không chốt lỗi. */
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
  controlTicks = 0U;
  processedTicks = 0U;
  lastWarningMs = 0U;
  warningReported = false;
  robotStatus = ROBOT_STATUS_INIT;
  ledTicks = 0U;
  ForkNavigation_Reset();
  LineLyapunov_Reset();
  SpeedPi_Reset();
  Robot_Print("ROBOT INIT\r\n");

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
  calibrationMode = !Calibration_Init();
  calibrationReported = false;
  if (calibrationMode)
  {
    Motor_Stop();
    Robot_Print("LINE CAL: TWO SURFACES; KEEP STILL ~10 S EACH; FOLLOW CAL WHITE/BLACK\r\n");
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
  if (process.phase != RUN_TO_LOAD && process.phase != STOP_LOAD &&
      process.phase != READ_COLOR &&
      process.phase != RUN_TO_FORK && process.phase != FORK &&
      process.phase != RUN_TO_END)
  {
    return;
  }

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
      Robot_HoldDrive("NO TIM2 TICK", NULL, 0.0f, 0.0f);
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
    Robot_HoldDrive("INVALID CONTROL PERIOD", NULL, 0.0f, 0.0f);
    return;
  }
  Motor_ReadSpeed(periodSeconds, &leftMeasuredRpm, &rightMeasuredRpm);
  /* Khởi tạo/tích phân của color sensor và I2C có thể kéo dài nhiều timer tick.
     Motor đã dừng trong READ_COLOR; dùng thời gian thực tế đã trôi qua để tính RPM. */
  if (elapsedTicks != 1U && process.phase != READ_COLOR)
  {
    LineLyapunov_Reset();
    ForkNavigation_InvalidateSample();
    process.endWhiteTicks = 0U;
    process.loadBlackTicks = 0U;
    /* Vẫn đọc mẫu hiện tại, dùng dt thực tế đã trôi qua cho encoder và PI. */
  }

  if (process.phase == READ_COLOR)
  {
    Robot_ReadColorTask();
    bool lineRead = LineSensor_Read(lineValues);
    Robot_LogStatus(Robot_PhaseName(process.phase), lineRead ? lineValues : NULL,
                    0.0f, false);
    return;
  }

  if (process.phase == STOP_LOAD)
  {
    bool lineRead = LineSensor_Read(lineValues);
    Robot_LogStatus("STOP_LOAD", lineRead ? lineValues : NULL, 0.0f, false);
    Robot_StopLoadTask(leftMeasuredRpm, rightMeasuredRpm);
    return;
  }

  if (!LineSensor_Read(lineValues))
  {
    Robot_HoldDrive("ADC READ FAIL", NULL, leftMeasuredRpm, rightMeasuredRpm);
    return;
  }

  /* Dừng trắng là tạm thời trong mọi pha đang chạy. Không đổi pha nhiệm vụ,
     vẫn quét ADC mỗi tick để tự chạy lại khi có line hợp lệ. */
  if (Robot_AllSensorsWhite(lineValues))
  {
    process.loadBlackTicks = 0U;
    if (process.endWhiteTicks < END_WHITE_CONFIRM_TICKS)
    {
      ++process.endWhiteTicks;
    }
    LineLyapunov_Reset();
    if (process.distanceStarted && !process.whitePaused &&
        process.endWhiteTicks >= END_WHITE_CONFIRM_TICKS)
    {
      Motor_Stop();
      SpeedPi_Reset();
      ForkNavigation_Reset();
      process.whitePaused = true;
      robotStatus = ROBOT_STATUS_STOPPED;
      Robot_Print("WHITE PAUSE 5/5; WAITING FOR LINE\r\n");
    }
    Robot_LogStatus(Robot_PhaseName(process.phase), lineValues, 0.0f, false);
    return;
  }
  process.endWhiteTicks = 0U;

  if (process.whitePaused)
  {
    if (!LineError_Calculate(lineValues, &errorMeters) ||
        !isfinite(leftMeasuredRpm) || !isfinite(rightMeasuredRpm))
    {
      Robot_HoldDrive("WAIT VALID LINE", lineValues,
                      leftMeasuredRpm, rightMeasuredRpm);
      return;
    }
    LineLyapunov_Reset();
    SpeedPi_Reset();
    ForkNavigation_Reset();
    process.whitePaused = false;
    /* Sau khi mất hẳn line trong nhánh, bám line được đặt lại bằng cả 5 mắt;
       không mang offset cặp sensor và reference cua cũ sang line mới. */
    if (process.phase == FORK)
    {
      Robot_EnterPhase(RUN_TO_END);
    }
    Robot_Print("LINE REACQUIRED; RESUME ALL 5 SENSORS\r\n");
  }

  if (process.phase == RUN_TO_LOAD && Robot_LoadZoneConfirmed(lineValues))
  {
    Motor_Stop();
    LineLyapunov_Reset();
    SpeedPi_Reset();
    process.stoppedTicks = 0U;
    process.lastColorInitMs = HAL_GetTick() - COLOR_INIT_RETRY_MS;
    robotStatus = ROBOT_STATUS_STOPPED;
    Robot_EnterPhase(STOP_LOAD);
    lastLogMs = HAL_GetTick() - UART_LOG_INTERVAL_MS;
    Robot_LogStatus("STOP_LOAD", lineValues, 0.0f, false);
    return;
  }

  if (process.phase == RUN_TO_FORK)
  {
    if (ForkNavigation_PatternConfirmed(lineValues))
    {
      if (process.cargoColor != COLOR_SENSOR_RED &&
          process.cargoColor != COLOR_SENSOR_BLUE)
      {
        Robot_HoldDrive("FORK COLOR MISSING", lineValues,
                        leftMeasuredRpm, rightMeasuredRpm);
        return;
      }
      ForkNavigation_Begin();
      LineLyapunov_Reset();
      Robot_EnterPhase(FORK);
      Robot_Print(process.cargoColor == COLOR_SENSOR_RED ?
                  "FORK SELECT RED LEFT\r\n" : "FORK SELECT BLUE RIGHT\r\n");
    }
  }

  if (!isfinite(leftMeasuredRpm) || !isfinite(rightMeasuredRpm))
  {
    Robot_HoldDrive("INVALID WHEEL SPEED", lineValues,
                    leftMeasuredRpm, rightMeasuredRpm);
    return;
  }

  bool selectedSideSeen = false;
  bool branchAcquired = false;
  bool estimatorSampleValid = true;
  /* Keep the selected group after acquisition; Reset() on the existing
     white-pause/reposition path still restores normal all-sensor tracking. */
  bool useBranchGroup = process.phase == FORK ||
                        (process.phase == RUN_TO_END && ForkNavigation_IsActive());
  bool lineValid = useBranchGroup ?
                   ForkNavigation_Calculate(lineValues,
                                            process.cargoColor == COLOR_SENSOR_RED,
                                            &errorMeters, &selectedSideSeen,
                                            &branchAcquired, &estimatorSampleValid) :
                   LineError_Calculate(lineValues, &errorMeters);
  if (!lineValid)
  {
    Robot_HoldDrive(process.phase == FORK ? "FORK LINE LOST" : "NO LINE",
                    lineValues, leftMeasuredRpm, rightMeasuredRpm);
    return;
  }

  if (process.phase == FORK)
  {
    if (ForkNavigation_AdvanceAcquisition(selectedSideSeen, branchAcquired))
    {
      /* The selected group already provides a real centre-referenced
         measurement. Do not switch to both branches or reset its history. */
      ForkNavigation_BeginExit();
      Robot_EnterPhase(RUN_TO_END);
      Robot_Print("FORK BRANCH ACQUIRED; FOLLOW LINE\r\n");
      estimatorSampleValid = true;
    }
  }

  if (!process.distanceStarted)
  {
    /* Line hợp lệ đầu tiên đánh dấu lúc bắt đầu đo hành trình để giám sát/log. */
    Motor_ResetDistance();
    process.distanceStarted = true;
  }

  float baseSpeed = ROBOT_CRUISE_SPEED_MPS;
  if (process.phase == FORK)
  {
    baseSpeed = ForkNavigation_SpeedMps();
  }
  if (!isfinite(errorMeters))
  {
    Robot_HoldDrive("INVALID LINE ERROR", lineValues,
                    leftMeasuredRpm, rightMeasuredRpm);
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
    Robot_HoldDrive("INVALID LYAPUNOV OUTPUT", lineValues,
                    leftMeasuredRpm, rightMeasuredRpm);
    return;
  }
  float leftSetRpm;
  float rightSetRpm;
  if (!Robot_AllocateWheelRpm(baseSpeed, &yawRate, &leftSetRpm, &rightSetRpm))
  {
    Robot_HoldDrive("INFEASIBLE WHEEL COMMAND", lineValues,
                    leftMeasuredRpm, rightMeasuredRpm);
    return;
  }

  SpeedPi_Update(leftSetRpm, rightSetRpm,
                 leftMeasuredRpm, rightMeasuredRpm, periodSeconds,
                 &leftDutyPercent, &rightDutyPercent);
  if (!isfinite(leftDutyPercent) || !isfinite(rightDutyPercent) ||
      leftDutyPercent < 0.0f || leftDutyPercent > 100.0f ||
      rightDutyPercent < 0.0f || rightDutyPercent > 100.0f)
  {
    SpeedPi_Reset();
    Robot_HoldDrive("INVALID PI OUTPUT", lineValues,
                    leftMeasuredRpm, rightMeasuredRpm);
    return;
  }
  Motor_SetDuty(leftDutyPercent, rightDutyPercent);
  robotStatus = ROBOT_STATUS_RUNNING;
  Robot_LogStatus(Robot_PhaseName(process.phase), lineValues, errorMeters,
                  estimatorSampleValid);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer == &htim2)
  {
    ++controlTicks;
    /* Nháy nhanh: chờ line; vừa: đang dừng tạm; chậm: đang chạy. */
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