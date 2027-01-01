#include "main.h"
#include "color_sensor.h"

#include <stdbool.h>
#include <stddef.h>

/* TCS34725/TCS34727: HAL expects a left-shifted 7-bit I2C address. */
#define TCS_ADDR            (0x29U << 1)
#define TCS_CMD             0x80U
#define TCS_REG_ENABLE      0x00U
#define TCS_REG_ATIME       0x01U
#define TCS_REG_CONTROL     0x0FU
#define TCS_REG_ID          0x12U
#define TCS_REG_STATUS      0x13U
#define TCS_REG_CDATA       0x14U

#define TCS_PON             0x01U
#define TCS_AEN             0x02U
#define TCS_AVALID          0x01U
#define I2C_TIMEOUT_MS      100U

#define CLEAR_MIN          200U                 // Below this level, reject the sample as too dark.
#define CLEAR_MAX        40000U                 // Above this level, reject the sample as too bright for the configured threshold.

#define RED_R_MIN           38                  // Rounded R/C must be at least 38%.
#define RED_R_MINUS_B       8                   // R ratio must exceed B by at least 8 percentage points.
#define RED_R_MINUS_G       4                   // R ratio must exceed G by at least 4 percentage points.

#define BLU_B_MIN           38                  // Rounded B/C must be at least 38%.
#define BLU_B_MINUS_R       8                   // B ratio must exceed R by at least 8 percentage points.
#define BLU_B_MINUS_G       1                   // B ratio must exceed G by at least 1 percentage point.

extern I2C_HandleTypeDef hi2c1;

static bool initialized;

/* ----- Main algorithm: RGBC sample -> light-level check -> Clear-normalized ratios -> RED/BLUE/NONE ----- */
ColorSensorColor ColorSensor_Detect(const ColorSensorSample *sample)
{
  /* ----- 1. Require a sample and Clear within CLEAR_MIN..CLEAR_MAX before classifying ----- */
  if (sample == NULL || sample->clear < CLEAR_MIN || sample->clear > CLEAR_MAX)
  {
    return COLOR_SENSOR_NONE;
  }

  /* ----- 2. Calculate R/C, G/C, B/C percentages, adding C/2 for rounding -----
   * Clear measures overall light intensity; do not use R + G + B as the denominator.
   */
  int32_t clear    = (int32_t)sample->clear;
  int32_t redPct   = ((int32_t)sample->red * 100 + clear / 2) / clear;
  int32_t greenPct = ((int32_t)sample->green * 100 + clear / 2) / clear;
  int32_t bluePct  = ((int32_t)sample->blue * 100 + clear / 2) / clear;

  /* ----- 3. Red: sufficient R, exceeding both B and G by the configured margins ----- */
  if (redPct >= RED_R_MIN &&
      redPct - bluePct >= RED_R_MINUS_B &&
      redPct - greenPct >= RED_R_MINUS_G)
  {
    return COLOR_SENSOR_RED;
  }
  /* ----- 4. Blue: sufficient B, exceeding both R and G by the configured margins ----- */
  if (bluePct >= BLU_B_MIN &&
      bluePct - redPct >= BLU_B_MINUS_R &&
      bluePct - greenPct >= BLU_B_MINUS_G)
  {
    return COLOR_SENSOR_BLUE;
  }
  return COLOR_SENSOR_NONE;                     // Neither set of conditions matched; color remains unknown.
}

/* ----- Support: initialize and communicate with the sensor to obtain RGBC samples ----- */
static HAL_StatusTypeDef Tcs_Write(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, TCS_ADDR, TCS_CMD | reg,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef Tcs_Read(uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(&hi2c1, TCS_ADDR, TCS_CMD | reg,
                          I2C_MEMADD_SIZE_8BIT, value, 1U, I2C_TIMEOUT_MS);
}

ColorSensorStatus ColorSensor_Init(uint8_t *deviceId)
{
  uint8_t id = 0U;
  initialized = false;
  if (deviceId != NULL)
  {
    *deviceId = 0U;
  }

  if (HAL_I2C_IsDeviceReady(&hi2c1, TCS_ADDR, 2U, I2C_TIMEOUT_MS) != HAL_OK)
  {
    return COLOR_SENSOR_NO_DEVICE;
  }
  if (Tcs_Read(TCS_REG_ID, &id) != HAL_OK)
  {
    return COLOR_SENSOR_ID_READ_ERROR;
  }
  if (deviceId != NULL)
  {
    *deviceId = id;
  }
  if (id != 0x44U && id != 0x4DU)
  {
    return COLOR_SENSOR_UNSUPPORTED_ID;
  }

  /* 0xD5 = 42 * 2.4 ms (~101 ms); CONTROL=1 selects 4x gain. */
  if (Tcs_Write(TCS_REG_ATIME, 0xD5U) != HAL_OK ||
      Tcs_Write(TCS_REG_CONTROL, 0x01U) != HAL_OK ||
      Tcs_Write(TCS_REG_ENABLE, TCS_PON) != HAL_OK)
  {
    return COLOR_SENSOR_CONFIG_ERROR;
  }
  HAL_Delay(3U); /* Start the oscillator after enabling PON. */
  if (Tcs_Write(TCS_REG_ENABLE, TCS_PON | TCS_AEN) != HAL_OK)
  {
    return COLOR_SENSOR_ENABLE_ERROR;
  }

  HAL_Delay(110U); /* Wait for the first integration to finish. */
  initialized = true;
  return COLOR_SENSOR_OK;
}

/* ----- Read one valid Clear/Red/Green/Blue sample; classification is performed separately ----- */
ColorSensorStatus ColorSensor_Read(ColorSensorSample *sample)
{
  uint8_t status = 0U;
  uint8_t raw[8];
  uint8_t verified[8];

  if (sample == NULL)
  {
    return COLOR_SENSOR_INVALID_ARGUMENT;
  }
  if (!initialized)
  {
    return COLOR_SENSOR_NOT_INITIALIZED;
  }
  if (Tcs_Read(TCS_REG_STATUS, &status) != HAL_OK)
  {
    return COLOR_SENSOR_STATUS_READ_ERROR;
  }
  if ((status & TCS_AVALID) == 0U)
  {
    return COLOR_SENSOR_NOT_READY;
  }

  /* Read addresses 0x14..0x1B individually using one-byte transactions. Avoid the
     multi-byte receive path that can repeat the last byte, turning B into 0x9797 instead of 0x0097.
     Still read the actual high byte, including when a channel exceeds 255. */
  for (uint32_t index = 0U; index < sizeof(raw); ++index)
  {
    if (Tcs_Read((uint8_t)(TCS_REG_CDATA + index), &raw[index]) != HAL_OK)
    {
      return COLOR_SENSOR_DATA_READ_ERROR;
    }
  }

  /* Separate transactions can straddle an ADC-result update. Publish a snapshot
     only when two consecutive reads agree; otherwise wait for the next call,
     rather than combining data from different integrations into one sample.
     Run this only during color reading, with the robot motors stopped. */
  for (uint32_t index = 0U; index < sizeof(verified); ++index)
  {
    if (Tcs_Read((uint8_t)(TCS_REG_CDATA + index), &verified[index]) != HAL_OK)
    {
      return COLOR_SENSOR_DATA_READ_ERROR;
    }
    if (verified[index] != raw[index])
    {
      return COLOR_SENSOR_NOT_READY;
    }
  }

  /* ----- Combine low/high bytes into four 16-bit values for ColorSensor_Detect ----- */
  sample->clear = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
  sample->red   = (uint16_t)raw[2] | ((uint16_t)raw[3] << 8);
  sample->green = (uint16_t)raw[4] | ((uint16_t)raw[5] << 8);
  sample->blue  = (uint16_t)raw[6] | ((uint16_t)raw[7] << 8);
  return COLOR_SENSOR_OK;
}
