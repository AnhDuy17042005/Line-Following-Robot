#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "robot_internal.h"

typedef enum
{
  CALIBRATION_IN_PROGRESS,
  CALIBRATION_SAVED,
  CALIBRATION_FAILED
} CalibrationStatus;

/* Call before HAL_Init to preserve the reset cause throughout startup. */
void Calibration_CaptureBootReason(void);
uint32_t Calibration_GetBootResetFlags(void);

/* Return true when saved calibration is loaded and valid for this firmware. */
bool Calibration_Init(void);
CalibrationStatus Calibration_Task(void);

#endif
