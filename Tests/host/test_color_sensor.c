#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../Core/Robot/color_sensor.c"

I2C_HandleTypeDef hi2c1;
static uint8_t registers[32];
static uint16_t commands[32];
static unsigned reads, multiReads, failAtRead, changeAtRead;
static uint32_t delayedMs;
static ColorSensorSample changedSample;

static void set_sample(ColorSensorSample sample)
{
  const uint16_t words[] = {sample.clear, sample.red, sample.green, sample.blue};
  for (unsigned index = 0U; index < 4U; ++index)
  {
    registers[0x14U + 2U * index] = (uint8_t)words[index];
    registers[0x15U + 2U * index] = (uint8_t)(words[index] >> 8);
  }
}

void HAL_Delay(uint32_t ms) { delayedMs += ms; }
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *bus, uint16_t address,
                                       uint32_t trials, uint32_t timeout)
{
  assert(bus == &hi2c1 && address == (0x29U << 1));
  assert(trials == 2U && timeout == 100U);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t address,
                                    uint16_t command, uint16_t addressSize,
                                    uint8_t *data, uint16_t size, uint32_t timeout)
{
  assert(bus == &hi2c1 && address == (0x29U << 1));
  assert(addressSize == I2C_MEMADD_SIZE_8BIT && size == 1U && timeout == 100U);
  assert((command & 0xE0U) == 0x80U);
  registers[command & 0x1FU] = *data;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t address,
                                   uint16_t command, uint16_t addressSize,
                                   uint8_t *data, uint16_t size, uint32_t timeout)
{
  assert(bus == &hi2c1 && address == (0x29U << 1));
  assert(addressSize == I2C_MEMADD_SIZE_8BIT && timeout == 100U);
  assert(command & 0x80U);
  ++reads;
  assert(reads <= sizeof(commands) / sizeof(commands[0]));
  commands[reads - 1U] = command;
  if (reads == failAtRead) return HAL_ERROR;
  if (reads == changeAtRead) set_sample(changedSample);
  unsigned reg = command & 0x1FU;
  assert(reg + size <= sizeof(registers));
  for (unsigned index = 0U; index < size; ++index) data[index] = registers[reg + index];
  if (size > 1U)
  {
    /* Model the observed fault: the final high byte repeats the preceding low byte. */
    ++multiReads;
    data[size - 1U] = data[size - 2U];
  }
  return HAL_OK;
}

static void reset_reads(void)
{
  reads = multiReads = failAtRead = changeAtRead = 0U;
  memset(commands, 0, sizeof(commands));
}
static void setup(void)
{
  memset(registers, 0, sizeof(registers));
  reset_reads();
  initialized = false;
  delayedMs = 0U;
  registers[0x12] = 0x44;
  registers[0x13] = 1;
  uint8_t id = 0U;
  assert(ColorSensor_Init(&id) == COLOR_SENSOR_OK && id == 0x44);
  assert(delayedMs == 113U && registers[0x00] == 3U);
  assert(registers[0x01] == 0xD5 && registers[0x0F] == 1U);
  reset_reads();
}
static void expect_sample(ColorSensorSample actual, ColorSensorSample expected)
{
  assert(actual.clear == expected.clear && actual.red == expected.red);
  assert(actual.green == expected.green && actual.blue == expected.blue);
}
static void expect_single_byte_trace(void)
{
  assert(reads == 17U && multiReads == 0U && commands[0] == 0x93U);
  for (unsigned pass = 0U; pass < 2U; ++pass)
    for (unsigned index = 0U; index < 8U; ++index)
      assert(commands[1U + 8U * pass + index] == 0x94U + index);
}

int main(void)
{
  setup();
  const ColorSensorSample red = {.clear=556, .red=247, .green=170, .blue=151};
  set_sample(red);
  uint8_t oldRaw[8];
  assert(HAL_I2C_Mem_Read(&hi2c1, 0x52, 0xB4, I2C_MEMADD_SIZE_8BIT,
                          oldRaw, sizeof(oldRaw), 100U) == HAL_OK);
  assert(oldRaw[6] == 0x97 && oldRaw[7] == 0x97); /* Old path yields 38807. */
  reset_reads();
  ColorSensorSample output;
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_OK);
  expect_sample(output, red);
  expect_single_byte_trace();
  assert(ColorSensor_Detect(&output) == COLOR_SENSOR_RED);

  const ColorSensorSample weakRed[] = {
    {.clear=336, .red=129, .green=113, .blue=99},
    {.clear=335, .red=128, .green=113, .blue=98},
    {.clear=284, .red=108, .green=95, .blue=83},
    {.clear=280, .red=107, .green=93, .blue=82}
  };
  for (unsigned index = 0U; index < sizeof(weakRed)/sizeof(weakRed[0]); ++index)
    assert(ColorSensor_Detect(&weakRed[index]) == COLOR_SENSOR_RED);

  const ColorSensorSample blue = {.clear=446, .red=94, .green=166, .blue=187};
  set_sample(blue); reset_reads();
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_OK);
  expect_sample(output, blue);
  expect_single_byte_trace();
  assert(ColorSensor_Detect(&output) == COLOR_SENSOR_BLUE);

  /* Measured weak blue samples: B/G varies by 1-2%, while B/R remains clearly separated. */
  const ColorSensorSample weakBlue[] = {
    {.clear=305, .red=66, .green=117, .blue=123},
    {.clear=306, .red=66, .green=118, .blue=123},
    {.clear=308, .red=67, .green=118, .blue=125},
    {.clear=279, .red=61, .green=107, .blue=112},
    {.clear=243, .red=53, .green=93, .blue=98},
    {.clear=232, .red=50, .green=88, .blue=93},
    {.clear=148, .red=30, .green=54, .blue=62},
    {.clear=149, .red=30, .green=55, .blue=63},
    {.clear=144, .red=29, .green=53, .blue=61},
    {.clear=147, .red=30, .green=54, .blue=62},
    {.clear=142, .red=29, .green=52, .blue=60},
    {.clear=120, .red=24, .green=44, .blue=51}
  };
  for (unsigned index = 0U; index < sizeof(weakBlue)/sizeof(weakBlue[0]); ++index)
    assert(ColorSensor_Detect(&weakBlue[index]) == COLOR_SENSOR_BLUE);
  const ColorSensorSample background = {.clear=345, .red=90, .green=135, .blue=122};
  assert(ColorSensor_Detect(&background) == COLOR_SENSOR_NONE);
  const ColorSensorSample dimBackground = {.clear=272, .red=69, .green=108, .blue=95};
  assert(ColorSensor_Detect(&dimBackground) == COLOR_SENSOR_NONE);
  const ColorSensorSample tooDark = {.clear=119, .red=24, .green=44, .blue=51};
  assert(ColorSensor_Detect(&tooDark) == COLOR_SENSOR_NONE);
  const ColorSensorSample darkBackground = {.clear=148, .red=39, .green=58, .blue=52};
  assert(ColorSensor_Detect(&darkBackground) == COLOR_SENSOR_NONE);
  const ColorSensorSample noLight = {0};
  assert(ColorSensor_Detect(&noLight) == COLOR_SENSOR_NONE);

  /* Preserve genuine high bytes, including equal bytes and full 16-bit values. */
  const ColorSensorSample large = {.clear=40000, .red=0x1234, .green=0xABCD, .blue=0x9797};
  set_sample(large); reset_reads();
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_OK);
  expect_sample(output, large);
  expect_single_byte_trace();
  const ColorSensorSample maximum = {65535,65535,65535,65535};
  set_sample(maximum); reset_reads();
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_OK);
  expect_sample(output, maximum);

  /* Never publish a partial sample when any data transaction fails. */
  const ColorSensorSample sentinel = {1001,1002,1003,1004};
  for (unsigned failed = 2U; failed <= 17U; ++failed)
  {
    set_sample(red); reset_reads(); failAtRead = failed; output = sentinel;
    assert(ColorSensor_Read(&output) == COLOR_SENSOR_DATA_READ_ERROR);
    expect_sample(output, sentinel);
    assert(reads == failed && multiReads == 0U);
  }

  /* A conversion completing during either pass must be retried as a whole. */
  const unsigned changePoints[] = {5U, 10U};
  for (unsigned index = 0U; index < sizeof(changePoints)/sizeof(changePoints[0]); ++index)
  {
    set_sample(red); reset_reads(); output = sentinel;
    changedSample = blue; changeAtRead = changePoints[index];
    assert(ColorSensor_Read(&output) == COLOR_SENSOR_NOT_READY);
    expect_sample(output, sentinel);
    reset_reads();
    assert(ColorSensor_Read(&output) == COLOR_SENSOR_OK);
    expect_sample(output, blue);
  }

  reset_reads(); failAtRead = 1U; output = sentinel;
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_STATUS_READ_ERROR);
  expect_sample(output, sentinel);
  reset_reads(); registers[0x13] = 0;
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_NOT_READY && reads == 1U);
  expect_sample(output, sentinel);
  reset_reads();
  assert(ColorSensor_Read(NULL) == COLOR_SENSOR_INVALID_ARGUMENT && reads == 0U);
  initialized = false;
  assert(ColorSensor_Read(&output) == COLOR_SENSOR_NOT_INITIALIZED && reads == 0U);
  puts("PASS: single-byte RGBC, duplicated-byte regression, red/blue detection, true 16-bit values, coherent snapshots and I2C failures");
  return 0;
}
