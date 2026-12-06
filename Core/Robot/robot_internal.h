#ifndef ROBOT_INTERNAL_H
#define ROBOT_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#define LINE_SENSOR_COUNT 5U
#define LINE_ADC_OVERSAMPLE 36U
#define CONTROL_PERIOD_S 0.01f
#define ROBOT_CRUISE_SPEED_MPS 0.35f
#define WHEEL_SPACING_M 0.190f
#define WHEEL_DIAMETER_M 0.080f
#define LINE_SENSOR_D_M 0.183f

bool LineSensor_Init(void);
bool LineSensor_Read(uint16_t values[LINE_SENSOR_COUNT]);
/* Cùng một đợt DMA: values để calib/UART, sums để chuẩn hóa không mất phần lẻ. */
bool LineSensor_ReadWithSums(uint16_t values[LINE_SENSOR_COUNT],
                             uint32_t sums[LINE_SENSOR_COUNT]);

bool LineError_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                         float *errorMeters);
bool LineError_CalculateSums(const uint32_t sums[LINE_SENSOR_COUNT],
                             float *errorMeters);
bool LineError_HasPartialLine(const uint16_t values[LINE_SENSOR_COUNT]);
void LineError_ResetFilter(void);
bool LineError_SetCalibration(const uint16_t white[LINE_SENSOR_COUNT],
                              const uint16_t black[LINE_SENSOR_COUNT]);
/* Các hàm hỗ trợ sensor đã calibration, dùng chung cho module điều hướng nhánh rẽ. */
bool LineError_GetSignals(const uint16_t values[LINE_SENSOR_COUNT],
                          float signals[LINE_SENSOR_COUNT]);
bool LineError_CalculateRange(const uint16_t values[LINE_SENSOR_COUNT],
                              uint32_t first, uint32_t last,
                              float *errorMeters);

void ForkNavigation_Reset(void);
bool ForkNavigation_PatternConfirmed(const uint16_t values[LINE_SENSOR_COUNT]);
void ForkNavigation_Begin(void);

/* Mẫu thiếu/trễ không được nối hai chuỗi xác nhận nhánh thành một. */
void ForkNavigation_InvalidateSample(void);
/*
 * Kết quả true có thể là handoff T3 tổng hợp.
 * Chỉ đưa mẫu có estimatorSampleValid=true vào bộ ước lượng.
 */
bool ForkNavigation_Calculate(const uint16_t values[LINE_SENSOR_COUNT],
                              bool turnLeft, float *errorMeters,
                              bool *selectedSideSeen, bool *branchAcquired,
                              bool *estimatorSampleValid);
bool ForkNavigation_AdvanceAcquisition(bool selectedSideSeen,
                                       bool branchAcquired);
float ForkNavigation_SpeedMps(void);
void ForkNavigation_BeginExit(void);
float ForkNavigation_UpdateYaw(float errorMeters, bool estimatorSampleValid,
                               bool turnLeft,
                               float leftRpm, float rightRpm,
                               float periodSeconds);
float ForkNavigation_UpdateExitYaw(float errorMeters, bool turnLeft,
                                   float speedMps, float leftRpm,
                                   float rightRpm, float periodSeconds);

void LineLyapunov_Reset(void);
/* Input/phép tính không hợp lệ reset lịch sử và trả NAN; bên gọi bỏ lệnh mới. */
float LineLyapunov_Update(float errorMeters, float speedRefMps,
                          float leftRpm, float rightRpm, float periodSeconds);
/* Chỉ dùng reference ban đầu đến khi cửa sổ curvature cập nhật theo quãng đường
   có đủ mẫu, sau đó chuyển dần sang curvature đo được với tau cấu hình;
   khi bám line thông thường, truyền giá trị 0 qua Update. */
float LineLyapunov_UpdateWithInitialOmegaRef(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef);
/* Giữ reference cho feedforward và e3* trong pha bắt nhánh; e3 và curvature
   estimator vẫn cập nhật. Reset lịch sử khi chuyển sang đo line bằng 5 mắt. */
float LineLyapunov_UpdateWithFixedOmegaRef(float errorMeters,
                                           float speedRefMps,
                                           float leftRpm, float rightRpm,
                                           float periodSeconds,
                                           float fixedOmegaRef);
float LineLyapunov_GetE3(void);
/* Feedforward đã lọc/giới hạn, được dùng trong luật điều khiển. */
float LineLyapunov_GetOmegaRef(void);
bool LineLyapunov_HasOmegaRefEstimate(void);
/* Giá trị chưa lọc theo phương trình (6.20), dùng để chẩn đoán nhiễu của estimator. */
float LineLyapunov_GetOmegaRefRaw(void);

void SpeedPi_Reset(void);
void SpeedPi_Update(float leftSetRpm, float rightSetRpm,
                    float leftMeasuredRpm, float rightMeasuredRpm,
                    float periodSeconds, float *leftDutyPercent,
                    float *rightDutyPercent);

bool Motor_Init(void);
void Motor_Stop(void);
void Motor_ReadEncoderCounts(uint16_t *leftCount, uint16_t *rightCount);
void Motor_ReadSpeed(float periodSeconds, float *leftRpm, float *rightRpm);
void Motor_ResetDistance(void);
float Motor_GetDistanceMm(void);
void Motor_GetTravelCounts(int32_t *leftCounts, int32_t *rightCounts);
void Motor_GetDriveState(uint32_t *leftPwmPercent,
                         uint32_t *rightPwmPercent, bool *standbyEnabled);
void Motor_SetDuty(float leftDutyPercent, float rightDutyPercent);

#endif
