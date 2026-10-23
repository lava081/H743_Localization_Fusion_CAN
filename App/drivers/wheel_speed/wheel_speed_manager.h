#ifndef WHEEL_SPEED_MANAGER_H
#define WHEEL_SPEED_MANAGER_H
#include "physical_wheel_speed.h"
#include "fusion_types.h"
#include "vehicle_can_config.h"
typedef enum { WHEEL_SOURCE_NONE=0, WHEEL_SOURCE_PHYSICAL=1, WHEEL_SOURCE_CAN=2 } wheel_source_t;
enum { WHEEL_SLIP_REASON_PHYSICAL_GNSS=1U, WHEEL_SLIP_REASON_PHYSICAL_CAN=2U, WHEEL_SLIP_REASON_LEFT_RIGHT=4U, WHEEL_SLIP_REASON_SENSOR_INSUFFICIENT=8U, WHEEL_SLIP_REASON_CAN_GNSS=16U };
typedef enum { WHEEL_STATE_PHYSICAL_ACTIVE=0, WHEEL_STATE_CAN_FALLBACK=1, WHEEL_STATE_NO_WHEEL_SPEED=2 } wheel_manager_state_t;
typedef struct {
  uint32_t timestamp_ms;
  fusion_input_time_t timing;
  float physical_fl_mps, physical_fr_mps;
  uint8_t physical_fl_valid, physical_fr_valid;
  float physical_vehicle_speed_mps; uint8_t physical_valid;
  float can_vehicle_speed_mps; uint8_t can_valid;
  float vehicle_speed_mps; wheel_source_t source;
  float lr_delta_mps, lr_delta_ratio, physical_can_delta_mps;
  uint8_t valid, quality, timeout, single_wheel_mode, direction_mismatch;
  uint8_t wheel_speed_mismatch, physical_can_mismatch, slip_suspected, slip_reason;
  uint32_t physical_age_ms, can_age_ms;
  uint8_t wheel_yaw_rate_valid;
} WheelSpeedData;
#define PHYSICAL_LOSS_CONFIRM_COUNT 3U
#define PHYSICAL_RECOVERY_CONFIRM_COUNT 5U
#define CAN_WHEEL_TIMEOUT_MS 500U
void WheelSpeedManager_Init(void);
void WheelSpeedManager_SetNavigationContext(uint32_t now, const gnss_sample_t *a, const gnss_sample_t *b, const imu_sample_t *imu);
void WheelSpeedManager_Update(uint32_t now_ms, const PhysicalWheelSpeed *physical, const wheel_sample_t *can_sample);
void WheelSpeedManager_GetLatest(WheelSpeedData *out);
wheel_manager_state_t WheelSpeedManager_State(void);
const char *WheelSpeedManager_SourceName(wheel_source_t source);
void WheelSpeedManager_SetSlipContext(float gnss_speed_mps, uint8_t gnss_valid, float gyro_z_rps, uint8_t gyro_valid);
void WheelSpeedManager_DiagnosticSnapshot(WheelSpeedData *out, float *gnss_speed, uint8_t *gnss_valid, uint32_t *sequence);
int WheelSpeedManager_DebugLine(uint32_t now_ms, char *buf, unsigned buflen);
#endif
