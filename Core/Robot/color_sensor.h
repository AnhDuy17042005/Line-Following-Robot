#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <stdint.h>

typedef struct
{
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
} ColorSensorSample;

typedef enum
{
  COLOR_SENSOR_NONE,
  COLOR_SENSOR_RED,
  COLOR_SENSOR_BLUE
} ColorSensorColor;

typedef enum
{
  COLOR_SENSOR_OK,
  COLOR_SENSOR_NO_DEVICE,
  COLOR_SENSOR_ID_READ_ERROR,
  COLOR_SENSOR_UNSUPPORTED_ID,
  COLOR_SENSOR_CONFIG_ERROR,
  COLOR_SENSOR_ENABLE_ERROR,
  COLOR_SENSOR_NOT_INITIALIZED,
  COLOR_SENSOR_NOT_READY,
  COLOR_SENSOR_STATUS_READ_ERROR,
  COLOR_SENSOR_DATA_READ_ERROR,
  COLOR_SENSOR_INVALID_ARGUMENT
} ColorSensorStatus;

/* Call with motors stopped: initialization waits for the first color
   integration to finish. deviceId may be NULL. */
ColorSensorStatus ColorSensor_Init(uint8_t *deviceId);
/* Read RGBC bytes at individual addresses and compare two consecutive snapshots.
   NOT_READY means no result is available or snapshots changed between the reads.
   Blocking I2C, 100 ms timeout per transaction; call only with robot motors stopped. */
ColorSensorStatus ColorSensor_Read(ColorSensorSample *sample);
ColorSensorColor ColorSensor_Detect(const ColorSensorSample *sample);

#endif
