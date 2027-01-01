#include "calibration.h"
#include "main.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define CAL_PAGE_A 0x0800F800UL
#define CAL_PAGE_B 0x0800FC00UL
#define CAL_FIRMWARE_END CAL_PAGE_A
#define CAL_MAGIC 0x4C494E45UL
#define CAL_FORMAT_VERSION 2UL                  // Two-surface format; reject records from the old sweep format.
#define CAL_COMMITTED 0xA55AU

/* Calibrate while stationary, first on white and then on black. */
#define CAL_SAMPLE_INTERVAL_MS 50U              // Minimum interval between the starts of consecutive readings.
#define CAL_STABLE_SAMPLES 200U                 // Consecutive samples required to meet the conditions in each phase.
#define CAL_STABLE_RANGE 150U                   // Each sensor's window max - min must not exceed 150 ADC counts.

#define CAL_MIN_SPAN 25U                        // Minimum black - white span for each sensor.
#define CAL_SURFACE_TIMEOUT_MS 30000U           // Maximum 30 seconds per surface, including retries.
#define CAL_INITIAL_SETTLE_MS 150U              // Wait before the first white sample.
#define CAL_WHITE_LED_INTERVAL_MS 350U
#define CAL_BLACK_LED_INTERVAL_MS 120U
#define CAL_PROGRESS_INTERVAL_MS 1000U

typedef struct
{
  uint32_t magic;
  uint32_t formatVersion;
  uint32_t firmwareCrc;
  uint32_t sequence;
  uint16_t white[LINE_SENSOR_COUNT];
  uint16_t black[LINE_SENSOR_COUNT];
  uint32_t checksum;
  uint16_t committed;
} CalibrationRecord;

_Static_assert(offsetof(CalibrationRecord, committed) % 2U == 0U,
               "Flash record must use halfwords");
_Static_assert(sizeof(CalibrationRecord) <= 1024U,
               "Calibration record must fit in one Flash page");

static uint32_t bootResetFlags;
static uint32_t firmwareCrc;
static uint32_t startMs;
static uint32_t nextSampleMs;
static uint32_t lastLedMs;
static uint32_t lastProgressMs;
typedef enum
{
  CAL_SURFACE_WHITE,
  CAL_SURFACE_BLACK
} CalibrationSurface;

static CalibrationSurface surface;              // Surface currently being measured: white or black.
static uint32_t stableSum[LINE_SENSOR_COUNT];   // Sum of accepted samples per sensor for averaging.
static uint16_t stableMin[LINE_SENSOR_COUNT];   // Minimum ADC reading per sensor in the current window.
static uint16_t stableMax[LINE_SENSOR_COUNT];   // Maximum ADC reading per sensor in the current window.
static uint16_t stableCount;                    // Accepted sample sets; each set contains all five sensors.

static uint16_t calLow[LINE_SENSOR_COUNT];      // Mean white reference for each sensor.
static uint16_t calHigh[LINE_SENSOR_COUNT];     // Mean black reference for each sensor.

static uint16_t lastSample[LINE_SENSOR_COUNT];
static bool lastSampleRead;
static CalibrationStatus status;                // Measuring, saved successfully, or failed.

extern UART_HandleTypeDef huart3;

/* Forward declarations keep orchestration and main algorithms first. */
static void Calibration_ResetWindow(void);
static void Calibration_BeginSurface(CalibrationSurface nextSurface);
static bool Calibration_ValuesValid(const CalibrationRecord *record);
static CalibrationStatus Calibration_Fail(const char *reason);
static bool Calibration_RecordValid(const CalibrationRecord *record);
static const CalibrationRecord *Calibration_LatestRecord(void);
static bool Calibration_Save(void);
static uint32_t Calibration_Crc32(const uint8_t *bytes, size_t length);
static void Calibration_PrintValues(const char *label);
static void Calibration_Print(const char *message);
static const char *Calibration_SurfaceName(void);
static void Calibration_PrintRow(const uint16_t values[LINE_SENSOR_COUNT],
                                 const char *result);

/* ----- 1. Startup: load saved white/black references or begin new calibration -----
 * True: references loaded; Robot_Init can enter operating mode.
 * False: Robot_Task must call Calibration_Task to collect both surfaces.
 */
bool Calibration_Init(void)
{
  firmwareCrc = Calibration_Crc32((const uint8_t *)FLASH_BASE,
                                   CAL_FIRMWARE_END - FLASH_BASE);
  const CalibrationRecord *record = Calibration_LatestRecord();
  bool powerReset = (bootResetFlags & RCC_CSR_PORRSTF) != 0U;
  bool pinReset = (bootResetFlags & RCC_CSR_PINRSTF) != 0U;
  bool softwareReset = (bootResetFlags & RCC_CSR_SFTRSTF) != 0U;
  bool watchdogReset = (bootResetFlags &
                        (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) != 0U;

  /* ----- Accept only valid records for this firmware; a pin-only reset forces recalibration -----
   * Prioritize POR because PINRSTF can also be set on power-up.
   * LineError_SetCalibration supplies references to signal normalization/e2 calculation.
   */
  if (record != NULL && record->firmwareCrc == firmwareCrc &&
      !(pinReset && !powerReset && !softwareReset && !watchdogReset) &&
      LineError_SetCalibration(record->white, record->black))
  {
    for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
    {
      calLow[index] = record->white[index];
      calHigh[index] = record->black[index];
    }
    Calibration_PrintValues("LOADED");
    status = CALIBRATION_SAVED;
    return true;
  }

  /* No usable record: clear old RAM references and begin with white. */
  status = CALIBRATION_IN_PROGRESS;
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    calLow[index] = 0U;
    calHigh[index] = 0U;
  }
  Calibration_Print("           |||          TCRT5000        |||             CALIBRATION\r\n");
  Calibration_Print("--------------------------------------------------------------------------\r\n");
  Calibration_Print("        ms |||   T1   T2   T3   T4   T5 ||| PHASE STABLE/200 RESULT\r\n");
  Calibration_BeginSurface(CAL_SURFACE_WHITE);
  return false;
}

/* ----- 2. Collect samples and advance WHITE -> BLACK -> SAVED -----
 * Each call handles only work that is due; never wait for all 200 samples in one loop.
 * An invalid reading on any sensor clears the accumulation window for all five.
 * Clearing the window does not restart the current surface's 30-second deadline.
 */
CalibrationStatus Calibration_Task(void)
{
  if (status != CALIBRATION_IN_PROGRESS)
  {
    return status;
  }

  /* ----- Check deadlines and sample schedule; LED/UART report progress ----- */
  uint32_t nowMs = HAL_GetTick();
  uint32_t ledInterval = surface == CAL_SURFACE_WHITE ?
                         CAL_WHITE_LED_INTERVAL_MS : CAL_BLACK_LED_INTERVAL_MS;
  if (nowMs - lastLedMs >= ledInterval)
  {
    lastLedMs = nowMs;
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
  }
  /* ----- Allow at most 30 seconds to measure each surface ----- */
  if (nowMs - startMs >= CAL_SURFACE_TIMEOUT_MS)
  {
    return Calibration_Fail(surface == CAL_SURFACE_WHITE ?
                              "FAILED WHITE TIMEOUT" : "FAILED BLACK TIMEOUT");
  }
  if (nowMs - lastProgressMs >= CAL_PROGRESS_INTERVAL_MS)
  {
    lastProgressMs = nowMs;
    char detail[80];
    (void)snprintf(detail, sizeof(detail),
                   "PROGRESS; SPREAD<=%u ADC; WAIT<=%lu MS",
                   (unsigned)CAL_STABLE_RANGE,
                   (unsigned long)CAL_SURFACE_TIMEOUT_MS);
    Calibration_PrintRow(lastSampleRead ? lastSample : NULL, detail);
  }

  /* ----- If sampling is not due, preserve progress and return ----- */
  if ((int32_t)(nowMs - nextSampleMs) < 0)
  {
    return status;
  }
  // Schedule the next reading without HAL_Delay.
  nextSampleMs = nowMs + CAL_SAMPLE_INTERVAL_MS;

  /* ----- Read all five ADC values; restart the window on read failure or ADC rail values ----- */
  uint16_t values[LINE_SENSOR_COUNT];     // Current readings of all five sensors.
  if (!LineSensor_Read(values))
  {
    lastSampleRead = false;
    Calibration_PrintRow(NULL, "RESET ADC READ FAILED");
    Calibration_ResetWindow();
    return status;
  }
  memcpy(lastSample, values, sizeof(lastSample));
  lastSampleRead = true;

  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    /* ----- Reject the sample set if any sensor reaches an ADC rail ----- */
    if (values[index] == 0U || values[index] >= 4095U)
    {
      char detail[48];
      (void)snprintf(detail, sizeof(detail), "RESET ADC RANGE T%u=%u",
                     (unsigned)(index + 1U), (unsigned)values[index]);
      Calibration_PrintRow(values, detail);
      Calibration_ResetWindow();
      return status;
    }
  }
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    /* ----- Black must exceed the accepted white reference by at least 25 ADC counts ----- */
    if (surface == CAL_SURFACE_BLACK &&
        (int32_t)values[index] - (int32_t)calLow[index] < (int32_t)CAL_MIN_SPAN)
    {
      char detail[64];
      (void)snprintf(detail, sizeof(detail),
                     "RESET CONTRAST T%u DELTA=%ld<%u ADC",
                     (unsigned)(index + 1U),
                     (long)((int32_t)values[index] - (int32_t)calLow[index]),
                     (unsigned)CAL_MIN_SPAN);
      Calibration_PrintRow(values, detail);
      Calibration_ResetWindow();
      return status;
    }
    /* ----- Calculate candidate window min/max including the current sample ----- */
    uint16_t low = values[index] < stableMin[index] ? values[index] : stableMin[index];
    uint16_t high = values[index] > stableMax[index] ? values[index] : stableMax[index];

    /* ----- Discard the entire window if its range exceeds 150 ADC counts ----- */
    if ((uint16_t)(high - low) > CAL_STABLE_RANGE)
    {
      char detail[64];
      (void)snprintf(detail, sizeof(detail),
                     "RESET SPREAD T%u MIN=%u MAX=%u RANGE=%u>%u",
                     (unsigned)(index + 1U), (unsigned)low, (unsigned)high,
                     (unsigned)(high - low), (unsigned)CAL_STABLE_RANGE);
      Calibration_PrintRow(values, detail);
      Calibration_ResetWindow();
      return status;
    }
  }

  /* ----- Update stored data only after all five sensors pass every check ----- */
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    if (values[index] < stableMin[index]) { stableMin[index] = values[index]; }
    if (values[index] > stableMax[index]) { stableMax[index] = values[index]; }
    stableSum[index] += values[index];    // Add the new reading to this sensor's sum.
  }
  ++stableCount;                          // Increment only after all five sensors pass the checks.
  if (stableCount < CAL_STABLE_SAMPLES)
  {
    return status;                        // Fewer than 200 sets: wait for the next call.
  }

  /* ----- After 200 samples, commit the rounded mean for each sensor ----- */
  // Select the reference array for the current phase.
  uint16_t *out = surface == CAL_SURFACE_WHITE ? calLow : calHigh;
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    // (Sum + N/2) / N.
    // out points to calLow or calHigh according to the current phase.
    out[index] = (uint16_t)((stableSum[index] + stableCount / 2U) / stableCount);
  }

  if (surface == CAL_SURFACE_WHITE)
  {
    char message[80];
    (void)snprintf(message, sizeof(message), "CAL WHITE READY ADC=%u,%u,%u,%u,%u\r\n",
                   (unsigned)calLow[0], (unsigned)calLow[1], (unsigned)calLow[2],
                   (unsigned)calLow[3], (unsigned)calLow[4]);
    Calibration_Print(message);
    // Keep white references and clear the window to begin black measurements.
    Calibration_BeginSurface(CAL_SURFACE_BLACK);
    return status;
  }

  /* ----- Both surfaces measured: validate once more before saving and applying ----- */
  CalibrationRecord candidate = {0};
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    candidate.white[index] = calLow[index];
    candidate.black[index] = calHigh[index];
  }
  if (!Calibration_ValuesValid(&candidate))
  {
    return Calibration_Fail("FAILED CONTRAST");
  }
  /* Erase/write Flash only after BOTH surfaces pass; then supply references to e2 calculation. */
  if (!Calibration_Save() || !LineError_SetCalibration(calLow, calHigh))
  {
    return Calibration_Fail("FAILED FLASH SAVE");
  }
  status = CALIBRATION_SAVED;
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  Calibration_PrintValues("DONE");
  return status;
}

/* ----- 3. Clear the window: restart the stable-sample sequence for all five sensors ----- */
static void Calibration_ResetWindow(void)
{
  stableCount = 0U;                             // Discard all old samples, including the sample that caused the failure.
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    stableSum[index] = 0U;
    stableMin[index] = UINT16_MAX;              // The next valid sample becomes the first minimum.
    stableMax[index] = 0U;                      // The next valid sample becomes the first maximum.
  }
}

/* ----- Begin a surface: clear the window and reset the phase timestamp ----- */
static void Calibration_BeginSurface(CalibrationSurface nextSurface)
{
  surface = nextSurface;
  Calibration_ResetWindow();
  lastSampleRead = false;
  startMs = HAL_GetTick();                      // Restart the 30-second deadline when changing surfaces.
  nextSampleMs = startMs + (surface == CAL_SURFACE_WHITE ?
                            CAL_INITIAL_SETTLE_MS : 0U);
  lastLedMs = startMs;
  lastProgressMs = startMs;
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  Calibration_Print(surface == CAL_SURFACE_WHITE ?
      "CAL WHITE: ALL 5 ON WHITE, RUNNING HEIGHT; HOLD STILL; LED SLOW\r\n" :
      "CAL BLACK: COVER ALL 5 WITH WIDE BLACK PATCH; HOLD STILL; LED FAST\r\n");
}

/* ----- 4. Validate all five reference pairs: valid ADC values and black >= white + 25 ----- */
static bool Calibration_ValuesValid(const CalibrationRecord *record)
{
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    if (record->white[index] == 0U || record->white[index] >= 4095U ||
        record->black[index] == 0U || record->black[index] >= 4095U ||
        record->black[index] < record->white[index] + CAL_MIN_SPAN)
    {
      return false;
    }
  }
  return true;
}

/* ----- Finish with failure; sampling resumes only after reinitialization ----- */
static CalibrationStatus Calibration_Fail(const char *reason)
{
  Calibration_PrintRow(lastSampleRead ? lastSample : NULL, reason);
  status = CALIBRATION_FAILED;
  Calibration_ResetWindow();
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  Calibration_PrintValues(reason);
  return status;
}

/* ----- 5. Flash read/write: validate commit marker, format, CRC, and references ----- */
static bool Calibration_RecordValid(const CalibrationRecord *record)
{
  return record->committed == CAL_COMMITTED &&
         record->magic == CAL_MAGIC &&
         record->formatVersion == CAL_FORMAT_VERSION &&
         record->checksum == Calibration_Crc32((const uint8_t *)record,
                                               offsetof(CalibrationRecord,
                                                        checksum)) &&
         Calibration_ValuesValid(record);
}

/* Choose the newest valid A/B page using its sequence number. */
static const CalibrationRecord *Calibration_LatestRecord(void)
{
  const CalibrationRecord *a = (const CalibrationRecord *)CAL_PAGE_A;
  const CalibrationRecord *b = (const CalibrationRecord *)CAL_PAGE_B;
  bool aValid = Calibration_RecordValid(a);
  bool bValid = Calibration_RecordValid(b);
  if (aValid && bValid)
  {
    return (int32_t)(a->sequence - b->sequence) > 0 ? a : b;
  }
  return aValid ? a : (bValid ? b : NULL);
}

/* Write the other page; write committed last to mark a completed record. */
static bool Calibration_Save(void)
{
  const CalibrationRecord *previous = Calibration_LatestRecord();
  uint32_t targetAddress = previous == (const CalibrationRecord *)CAL_PAGE_A ?
                           CAL_PAGE_B : CAL_PAGE_A;
  CalibrationRecord record = {0};
  record.magic = CAL_MAGIC;
  record.formatVersion = CAL_FORMAT_VERSION;
  record.firmwareCrc = firmwareCrc;
  record.sequence = previous == NULL ? 1U : previous->sequence + 1U;
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    record.white[index] = calLow[index];
    record.black[index] = calHigh[index];
  }
  record.checksum = Calibration_Crc32((const uint8_t *)&record,
                                      offsetof(CalibrationRecord, checksum));
  record.committed = CAL_COMMITTED;

  if (HAL_FLASH_Unlock() != HAL_OK)
  {
    return false;
  }
  FLASH_EraseInitTypeDef erase = {0};
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = targetAddress;
  erase.NbPages = 1U;
  uint32_t pageError = 0U;
  bool saved = HAL_FLASHEx_Erase(&erase, &pageError) == HAL_OK;
  const uint8_t *bytes = (const uint8_t *)&record;
  for (uint32_t offset = 0U;
       saved && offset < offsetof(CalibrationRecord, committed);
       offset += 2U)
  {
    uint16_t halfword = (uint16_t)bytes[offset] |
                        ((uint16_t)bytes[offset + 1U] << 8U);
    saved = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                              targetAddress + offset, halfword) == HAL_OK;
  }
  if (saved)
  {
    saved = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                              targetAddress + offsetof(CalibrationRecord,
                                                        committed),
                              CAL_COMMITTED) == HAL_OK;
  }
  (void)HAL_FLASH_Lock();
  return saved && Calibration_RecordValid(
                    (const CalibrationRecord *)(uintptr_t)targetAddress) &&
         ((const CalibrationRecord *)(uintptr_t)targetAddress)->firmwareCrc == firmwareCrc;
}

/* CRC checks data integrity and identifies firmware changes. */
static uint32_t Calibration_Crc32(const uint8_t *bytes, size_t length)
{
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t index = 0U; index < length; ++index)
  {
    crc ^= bytes[index];
    for (uint8_t bit = 0U; bit < 8U; ++bit)
    {
      crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320UL : 0UL);
    }
  }
  return ~crc;
}

/* ----- 6. Support: preserve reset cause and report status through UART/LED ----- */
void Calibration_CaptureBootReason(void)
{
  bootResetFlags = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
}

uint32_t Calibration_GetBootResetFlags(void)
{
  return bootResetFlags;
}

static void Calibration_PrintValues(const char *label)
{
  uint32_t validSensors = 0U;
  for (uint32_t index = 0U; index < LINE_SENSOR_COUNT; ++index)
  {
    if (calLow[index] > 0U && calLow[index] < 4095U &&
        calHigh[index] > 0U && calHigh[index] < 4095U &&
        calHigh[index] >= calLow[index] + CAL_MIN_SPAN)
    {
      ++validSensors;
    }
  }
  char message[128];
  int length = snprintf(message, sizeof(message),
                        "CAL %s OK=%lu/5 WHITE=%u,%u,%u,%u,%u BLACK=%u,%u,%u,%u,%u\r\n",
                        label, (unsigned long)validSensors,
                        (unsigned)calLow[0], (unsigned)calLow[1],
                        (unsigned)calLow[2], (unsigned)calLow[3],
                        (unsigned)calLow[4], (unsigned)calHigh[0],
                        (unsigned)calHigh[1], (unsigned)calHigh[2],
                        (unsigned)calHigh[3], (unsigned)calHigh[4]);
  if (length > 0 && length < (int)sizeof(message))
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message,
                            (uint16_t)length, 20U);
  }
}

static void Calibration_Print(const char *message)
{
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)message,
                          (uint16_t)strlen(message), 20U);
}

static const char *Calibration_SurfaceName(void)
{
  return surface == CAL_SURFACE_WHITE ? "WHITE" : "BLACK";
}

/* Calibration mode only: each row contains one sample set from all five sensors.
   On ADC failure, print --- instead of uninitialized values. */
static void Calibration_PrintRow(const uint16_t values[LINE_SENSOR_COUNT],
                                 const char *result)
{
  char sensors[32];
  if (values != NULL)
  {
    (void)snprintf(sensors, sizeof(sensors), "%4u %4u %4u %4u %4u",
                   (unsigned)values[0], (unsigned)values[1],
                   (unsigned)values[2], (unsigned)values[3],
                   (unsigned)values[4]);
  }
  else
  {
    (void)snprintf(sensors, sizeof(sensors), " ---  ---  ---  ---  ---");
  }

  char message[160];
  int length = snprintf(message, sizeof(message),
                        "%10lu ||| %s ||| CAL %s STABLE=%u/%u %s\r\n",
                        (unsigned long)HAL_GetTick(), sensors,
                        Calibration_SurfaceName(), (unsigned)stableCount,
                        (unsigned)CAL_STABLE_SAMPLES, result);
  if (length > 0 && length < (int)sizeof(message))
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message,
                            (uint16_t)length, 20U);
  }
}
