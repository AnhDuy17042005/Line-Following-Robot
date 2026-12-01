#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "robot_internal.h"

typedef enum
{
  CALIBRATION_IN_PROGRESS,
  CALIBRATION_SAVED,
  CALIBRATION_FAILED
} CalibrationStatus;

/* Gọi trước HAL_Init để nguyên nhân reset không bị mất trong quá trình khởi động. */
void Calibration_CaptureBootReason(void);
uint32_t Calibration_GetBootResetFlags(void);

/* Trả về true khi nạp được calibration đã lưu và hợp lệ với firmware này. */
bool Calibration_Init(void);
CalibrationStatus Calibration_Task(void);

#endif
