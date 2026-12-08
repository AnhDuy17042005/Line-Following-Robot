#include "main.h"
#include "color_sensor.h"

#include <stdbool.h>
#include <stddef.h>

/* TCS34725/TCS34727: HAL yêu cầu địa chỉ I2C 7 bit được dịch trái. */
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

/* Khối xanh tối thực tế cho Clear khoảng 230–280; dưới 200 vẫn bỏ mẫu tối. */
#define CLEAR_MIN          200U
#define CLEAR_MAX        40000U

#define RED_R_MIN           38
#define RED_R_MINUS_B       8
/* Mẫu đỏ tối vẫn hơn G 4–5% và hơn B ít nhất 9%. */
#define RED_R_MINUS_G       4

#define BLU_B_MIN           38
#define BLU_B_MINUS_R       8
/* Clear gần 300: chênh 5–7 ADC giữa B/G chỉ còn 1–2% sau lượng tử hóa. */
#define BLU_B_MINUS_G       1

extern I2C_HandleTypeDef hi2c1;

static bool initialized;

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

  /* 0xD5 = 42 * 2.4 ms (~101 ms); CONTROL=1 đặt gain 4x. */
  if (Tcs_Write(TCS_REG_ATIME, 0xD5U) != HAL_OK ||
      Tcs_Write(TCS_REG_CONTROL, 0x01U) != HAL_OK ||
      Tcs_Write(TCS_REG_ENABLE, TCS_PON) != HAL_OK)
  {
    return COLOR_SENSOR_CONFIG_ERROR;
  }
  HAL_Delay(3U); /* Khởi động oscillator sau khi bật PON. */
  if (Tcs_Write(TCS_REG_ENABLE, TCS_PON | TCS_AEN) != HAL_OK)
  {
    return COLOR_SENSOR_ENABLE_ERROR;
  }

  HAL_Delay(110U); /* Chờ lần tích phân đầu tiên hoàn tất. */
  initialized = true;
  return COLOR_SENSOR_OK;
}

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

  /* Đọc riêng từng địa chỉ 0x14..0x1B bằng giao dịch một byte. Tránh đường
     nhận nhiều byte có thể lặp byte cuối, làm B thành 0x9797 thay vì 0x0097.
     Vẫn đọc đủ byte cao thật, kể cả khi giá trị kênh lớn hơn 255. */
  for (uint32_t index = 0U; index < sizeof(raw); ++index)
  {
    if (Tcs_Read((uint8_t)(TCS_REG_CDATA + index), &raw[index]) != HAL_OK)
    {
      return COLOR_SENSOR_DATA_READ_ERROR;
    }
  }

  /* Các giao dịch rời có thể đi qua thời điểm cập nhật kết quả ADC. Chỉ
     công bố snapshot khi hai lượt đọc liên tiếp giống nhau; khác nhau thì
     chờ lần gọi sau, không ghép dữ liệu từ hai lần tích phân vào một mẫu.
     Chỉ thực hiện khi đọc màu, motor robot đã dừng. */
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

  sample->clear = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
  sample->red   = (uint16_t)raw[2] | ((uint16_t)raw[3] << 8);
  sample->green = (uint16_t)raw[4] | ((uint16_t)raw[5] << 8);
  sample->blue  = (uint16_t)raw[6] | ((uint16_t)raw[7] << 8);
  return COLOR_SENSOR_OK;
}

ColorSensorColor ColorSensor_Detect(const ColorSensorSample *sample)
{
  if (sample == NULL || sample->clear < CLEAR_MIN || sample->clear > CLEAR_MAX)
  {
    return COLOR_SENSOR_NONE;
  }

  int32_t clear    = (int32_t)sample->clear;
  int32_t redPct   = ((int32_t)sample->red * 100 + clear / 2) / clear;
  int32_t greenPct = ((int32_t)sample->green * 100 + clear / 2) / clear;
  int32_t bluePct  = ((int32_t)sample->blue * 100 + clear / 2) / clear;

  if (redPct >= RED_R_MIN &&
      redPct - bluePct >= RED_R_MINUS_B &&
      redPct - greenPct >= RED_R_MINUS_G)
  {
    return COLOR_SENSOR_RED;
  }
  if (bluePct >= BLU_B_MIN &&
      bluePct - redPct >= BLU_B_MINUS_R &&
      bluePct - greenPct >= BLU_B_MINUS_G)
  {
    return COLOR_SENSOR_BLUE;
  }
  return COLOR_SENSOR_NONE;
}
