#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#define GPIO_PIN_RESET 0

/* Simulate only the HAL functionality needed for calibration reset paths. */
typedef struct { uint32_t CSR; } MockRcc;
static MockRcc mockRcc;
#define RCC (&mockRcc)
#define RCC_CSR_PORRSTF 1U
#define RCC_CSR_PINRSTF 2U
#define RCC_CSR_SFTRSTF 4U
#define RCC_CSR_IWDGRSTF 8U
#define RCC_CSR_WWDGRSTF 16U
#define __HAL_RCC_CLEAR_RESET_FLAGS() (RCC->CSR = 0U)
#define FLASH_BASE 0x08000000UL
#define FLASH_TYPEERASE_PAGES 1U
#define FLASH_TYPEPROGRAM_HALFWORD 1U
typedef struct { uint32_t TypeErase, PageAddress, NbPages; } FLASH_EraseInitTypeDef;
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *, uint32_t *);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t, uint32_t, uint32_t);

#include "../../Core/Robot/calibration.c"

UART_HandleTypeDef huart3;
static uint32_t testMs;
static uint16_t adc[LINE_SENSOR_COUNT];
static bool adcReadable;
static char output[4096];
static size_t outputLength;

uint32_t HAL_GetTick(void) { return testMs; }
void HAL_GPIO_WritePin(int port, int pin, int state)
{ (void)port; (void)pin; (void)state; }
void HAL_GPIO_TogglePin(int port, int pin) { (void)port; (void)pin; }
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                      uint16_t length, uint32_t timeout)
{
  assert(uart == &huart3 && timeout == 20U);
  assert(outputLength + length < sizeof(output));
  memcpy(output + outputLength, data, length);
  outputLength += length;
  output[outputLength] = '\0';
  return HAL_OK;
}
bool LineSensor_Read(uint16_t values[LINE_SENSOR_COUNT])
{
  if (!adcReadable) return false;
  memcpy(values, adc, sizeof(adc));
  return true;
}
HAL_StatusTypeDef HAL_FLASH_Unlock(void) { assert(0); return HAL_ERROR; }
HAL_StatusTypeDef HAL_FLASH_Lock(void) { assert(0); return HAL_ERROR; }
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *error)
{ (void)erase; (void)error; assert(0); return HAL_ERROR; }
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t address, uint32_t value)
{ (void)type; (void)address; (void)value; assert(0); return HAL_ERROR; }

static void sample(uint16_t a, uint16_t b, uint16_t c, uint16_t d, uint16_t e)
{
  adc[0] = a; adc[1] = b; adc[2] = c; adc[3] = d; adc[4] = e;
}

int main(void)
{
  surface = CAL_SURFACE_BLACK;
  status = CALIBRATION_IN_PROGRESS;
  for (uint32_t i = 0U; i < LINE_SENSOR_COUNT; ++i) calLow[i] = 1000U;
  Calibration_ResetWindow();
  startMs = nextSampleMs = lastLedMs = lastProgressMs = testMs = 0U;
  lastSampleRead = false;
  adcReadable = true;

  sample(1200,1200,1200,1200,1200);
  assert(Calibration_Task() == CALIBRATION_IN_PROGRESS && stableCount == 1U);
  testMs = 50U; sample(1200,1410,1200,1200,1200);
  assert(Calibration_Task() == CALIBRATION_IN_PROGRESS && stableCount == 0U);
  assert(strstr(output, "50 ||| 1200 1410 1200 1200 1200 ||| CAL BLACK STABLE=1/200 RESET SPREAD T2 MIN=1200 MAX=1410 RANGE=210>150"));

  testMs = 100U; sample(1200,1200,1010,1200,1200);
  assert(Calibration_Task() == CALIBRATION_IN_PROGRESS && stableCount == 0U);
  assert(strstr(output, "RESET CONTRAST T3 DELTA=10<25 ADC"));

  testMs = 150U; sample(1200,1200,1200,4095,1200);
  assert(Calibration_Task() == CALIBRATION_IN_PROGRESS && stableCount == 0U);
  assert(strstr(output, "RESET ADC RANGE T4=4095"));

  testMs = 200U; adcReadable = false;
  assert(Calibration_Task() == CALIBRATION_IN_PROGRESS && stableCount == 0U);
  assert(strstr(output, "---  ---  ---  ---  --- ||| CAL BLACK STABLE=0/200 RESET ADC READ FAILED"));

  testMs = 1000U; adcReadable = true; sample(1200,1200,1200,1200,1200);
  assert(Calibration_Task() == CALIBRATION_IN_PROGRESS && stableCount == 1U);
  assert(strstr(output, "---  ---  ---  ---  --- ||| CAL BLACK STABLE=0/200 PROGRESS"));

  testMs = CAL_SURFACE_TIMEOUT_MS;
  assert(Calibration_Task() == CALIBRATION_FAILED);
  assert(strstr(output, "1200 1200 1200 1200 1200 ||| CAL BLACK STABLE=1/200 FAILED BLACK TIMEOUT"));
  puts("PASS: calibration ADC rows, reset reasons, timeout, and unchanged stable window");
  return 0;
}
