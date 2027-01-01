#include "main.h"
#include "robot_internal.h"

#define ENCODER_COUNTS_PER_REVOLUTION 1320.0f   // Encoder counts per wheel revolution in the current configuration.
/* M1 connects to AO2/BO2; encoder channel C1 must connect to TIM3 CH2. */
/* A forward command must turn both wheels forward and produce positive encoder RPM. */
#define LEFT_FORWARD_IN1_STATE GPIO_PIN_SET
#define RIGHT_FORWARD_IN1_STATE GPIO_PIN_RESET
#define LEFT_ENCODER_FORWARD_SIGN 1.0f
#define RIGHT_ENCODER_FORWARD_SIGN 1.0f

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

static uint16_t previousLeftCount;              // Left-wheel CNT at the previous speed reading.
static uint16_t previousRightCount;             // Right-wheel CNT at the previous speed reading.
static int32_t leftTravelCounts;                // Signed left travel since the last ResetDistance.
static int32_t rightTravelCounts;               // Signed right travel since the last ResetDistance.

/* ----- 1. Encoder readings -> count differences -> RPM and accumulated wheel travel -----
 * periodSeconds is the actual time between readings [s]; the caller ensures it is positive.
 * Timers count encoder pulses; this function only reads CNT, without software pulse counting.
 */
void Motor_ReadSpeed(float periodSeconds, float *leftRpm, float *rightRpm)
{
  uint16_t leftCount;
  uint16_t rightCount;

  /* ----- Read current CNT for both wheels ----- */
  Motor_ReadEncoderCounts(&leftCount, &rightCount);

  /* ----- New counts accumulated during the measurement interval ----- */
  int16_t leftDelta = (int16_t)(leftCount - previousLeftCount);
  int16_t rightDelta = (int16_t)(rightCount - previousRightCount);

  /* ----- Convert one count in interval dt into RPM ----- */
  float rpmPerCount = 60.0f / (ENCODER_COUNTS_PER_REVOLUTION * periodSeconds);

  /* ----- Save current readings as the references for the next measurement ----- */
  previousLeftCount = leftCount;
  previousRightCount = rightCount;

  /* ----- Add the measured movement to each wheel's accumulated travel ----- */
  leftTravelCounts += (int32_t)((float)leftDelta * LEFT_ENCODER_FORWARD_SIGN);
  rightTravelCounts += (int32_t)((float)rightDelta * RIGHT_ENCODER_FORWARD_SIGN);

  /* ----- Return measured speed; sign factors define forward rotation as positive RPM ----- */
  /* ----- RPM = (delta_count/1320) * (60/delta_t) ----- */
  *leftRpm = (float)leftDelta * rpmPerCount * LEFT_ENCODER_FORWARD_SIGN;
  *rightRpm = (float)rightDelta * rpmPerCount * RIGHT_ENCODER_FORWARD_SIGN;
}

/* ----- 2. Accept 0..100% PI duty, write PWM, and set both wheels forward -----
 * The current code commands forward only; duty sign does not select reverse.
 */
void Motor_SetDuty(float leftDutyPercent, float rightDutyPercent)
{
  // One PWM period contains ARR + 1 timer counts.
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;

  /* ----- Convert duty percent into CCR; add 0.5 for rounding ----- */
  uint32_t leftPulse = (uint32_t)(period * leftDutyPercent / 100.0f + 0.5f);
  uint32_t rightPulse = (uint32_t)(period * rightDutyPercent / 100.0f + 0.5f);

  /* ----- TIM4 CH4 drives left PWM; CH3 drives right PWM ----- */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, leftPulse);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, rightPulse);

  /* ----- AIN controls the left wheel, BIN the right; drive each pair to opposite levels ----- */
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, LEFT_FORWARD_IN1_STATE);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin,
                    LEFT_FORWARD_IN1_STATE == GPIO_PIN_SET ?
                    GPIO_PIN_RESET : GPIO_PIN_SET);

  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, RIGHT_FORWARD_IN1_STATE);
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin,
                    RIGHT_FORWARD_IN1_STATE == GPIO_PIN_SET ?
                    GPIO_PIN_RESET : GPIO_PIN_SET);

  // Enable the motor driver.
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
}

/* ----- 3. Mean wheel travel -> signed distance [mm] -----
 * Only convert accumulated counts; this function does not take new encoder readings.
 */
float Motor_GetDistanceMm(void)
{
  /* ----- One count equals wheel circumference / 1320; wheel diameter is 0.080 m ----- */
  const float mmPerCount = 3.14159265f * WHEEL_DIAMETER_M * 1000.0f /
                           ENCODER_COUNTS_PER_REVOLUTION;

  /* ----- Average the travel of both wheels ----- */
  return 0.5f * (float)(leftTravelCounts + rightTravelCounts) * mmPerCount;
}

/* Read 16-bit counters: TIM1 for the left wheel, TIM3 for the right. */
void Motor_ReadEncoderCounts(uint16_t *leftCount, uint16_t *rightCount)
{
  *leftCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  *rightCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
}

/* Use the current position as a new origin and clear travel; do not zero hardware CNT. */
void Motor_ResetDistance(void)
{
  Motor_ReadEncoderCounts(&previousLeftCount, &previousRightCount);
  leftTravelCounts = 0;
  rightTravelCounts = 0;
}

/* ----- Support: start encoders/PWM and capture initial counter references ----- */
bool Motor_Init(void)
{
  Motor_Stop();
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK)
  {
    Motor_Stop();
    return false;
  }

  Motor_ResetDistance();
  return true;
}

/* Stop driving: pull STBY low, zero PWM, and pull direction pins low. */
void Motor_Stop(void)
{
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin | AIN2_Pin | BIN1_Pin | BIN2_Pin,
                    GPIO_PIN_RESET);
}

/* Expose accumulated wheel travel counts to other modules. */
void Motor_GetTravelCounts(int32_t *leftCounts, int32_t *rightCounts)
{
  *leftCounts = leftTravelCounts;
  *rightCounts = rightTravelCounts;
}

/* Read applied duty and STBY for monitoring; this does not measure motor speed. */
void Motor_GetDriveState(uint32_t *leftPwmPercent,
                         uint32_t *rightPwmPercent, bool *standbyEnabled)
{
  // One PWM period contains ARR + 1 timer counts.
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;
  *leftPwmPercent = 100U * __HAL_TIM_GET_COMPARE(&htim4, TIM_CHANNEL_4) /
                    period;
  *rightPwmPercent = 100U * __HAL_TIM_GET_COMPARE(&htim4, TIM_CHANNEL_3) /
                     period;
  *standbyEnabled = HAL_GPIO_ReadPin(STBY_GPIO_Port, STBY_Pin) == GPIO_PIN_SET;
}
