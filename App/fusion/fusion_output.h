#ifndef FUSION_OUTPUT_H
#define FUSION_OUTPUT_H
#include <stdint.h>
#include "fusion_timing.h"

typedef enum {
  FUSION_MODE_NO_SENSORS = 0,
  FUSION_MODE_GNSS_ONLY,
  FUSION_MODE_IMU_ONLY,
  FUSION_MODE_WHEEL_ONLY,
  FUSION_MODE_GNSS_IMU,
  FUSION_MODE_GNSS_WHEEL,
  FUSION_MODE_IMU_WHEEL,
  FUSION_MODE_FULL
} fusion_mode_t;

enum {
  FUSION_ESTIMATE_GEODETIC=1U,
  FUSION_ESTIMATE_LOCAL=2U,
  FUSION_ESTIMATE_HEADING=4U,
  FUSION_ESTIMATE_SPEED=8U,
  FUSION_ESTIMATE_GNSS_ACCURACY=16U
};
typedef struct {
  fusion_timing_snapshot_t timing;
  uint8_t estimate_flags; /* values observed/estimated at least once; validity is independent */
  double latitude;
  double longitude;
  float altitude;
  float roll;
  float pitch;
  float yaw; /* radians, north zero, clockwise */
  float velocity_x; /* ENU east m/s; velocity_y is north */
  float velocity_y;
  uint8_t gnss_a_valid; /* accepted absolute source, raw health is in fusion_frame_t */
  uint8_t gnss_b_valid;
  uint8_t imu_valid;
  uint8_t fix_type;
  float position_accuracy; /* last GNSS hAcc, current only when absolute_position_valid; not DR covariance */
  uint32_t timestamp_ms;
  fusion_mode_t mode;
  uint8_t position_valid;
  uint8_t velocity_valid; /* alias of velocity_vector_valid (legacy logger) */
  uint8_t attitude_valid;
  uint8_t wheel_valid;
  uint8_t wheel_source;
  float local_x_m; /* ENU east; local_y is north, aliases local_east/north */
  float local_y_m;
  float local_east_m;
  float local_north_m;
  uint8_t absolute_position_valid;
  uint8_t speed_valid;
  uint8_t velocity_vector_valid;
  float vehicle_speed_mps;
  uint8_t heading_valid;
  uint8_t fused_heading_valid;
  float wheel_distance_m;
} FusionPose_t;

uint8_t Fusion_GetPose(FusionPose_t *pose);
void Fusion_Output_Update(const FusionPose_t *pose);
const char *Fusion_Mode_Name(fusion_mode_t mode);
fusion_mode_t Fusion_SelectMode(uint8_t gnss_ok, uint8_t imu_ok, uint8_t wheel_ok);
#endif
