#ifndef FUSION_PIPELINE_H
#define FUSION_PIPELINE_H
#include "fusion_types.h"
#include "fusion_timing.h"
#include "fusion_gyro_calibration.h"
#include "wheel_speed_manager.h"

#include "fusion_nav_config.h"

typedef enum {
  FUSION_POSITION_NONE = 0,
  FUSION_POSITION_GNSS = 1,
  FUSION_POSITION_DR = 2
} fusion_position_source_t;
typedef struct {
  uint8_t dr_active, continuous, origin_valid, heading_aligned;
  uint8_t recovery_count;
  uint8_t limit_exceeded;
  uint8_t stationary, static_hold, static_degraded, drift_reject_count;
  uint8_t gnss_speed_observed, gnss_speed_consistent;
  uint8_t heading_alignment_source; /* 0 none, 1 dual, 2 course, 3 provisional, 4 manual coarse */
  uint8_t aiding_level, aiding_target, static_yaw_hold;
  uint32_t aiding_interval_ms, position_corrections, imu_yaw_rejects;
  uint8_t heading_reference_valid, heading_recovery;
  uint32_t heading_aid_age_ms;
  float dual_heading_accuracy_deg;
  float imu_yaw_bias_deg, manual_heading_error_deg;
  fusion_position_source_t position_source;
  uint32_t dr_age_ms, aiding_age_ms, rejected_gnss, rejected_heading, time_gaps, reanchors;
  float dr_distance_m;
  double origin_latitude_deg, origin_longitude_deg;
} fusion_nav_diag_t;

void fusion_pipeline_init(void);
void fusion_pipeline_set_time_interfaces(fusion_evaluation_clock_fn_t,fusion_gnss_measurement_fn_t);
/* Preserve navigation estimates but retire all provenance in an old counter
 * domain; a timer discontinuity must not reuse old consumed-input ticks. */
void fusion_pipeline_invalidate_timing(void);
void fusion_pipeline_set_wheel_speed(const WheelSpeedData *wheel_speed);
void fusion_pipeline_step_100hz(uint32_t now_ms);
void fusion_pipeline_set_faults(uint32_t faults);
const fusion_frame_t *fusion_pipeline_output(void);
const fusion_nav_diag_t *fusion_navigation_diag(void);
const fusion_gyro_calibration_t *fusion_gyro_calibration_diag(void);
void fusion_heading_diag(float *imu_deg, float *dual_deg, uint8_t *valid,
                         uint8_t *carr, uint32_t *age_ms, float *error_deg,
                         float *fused_deg, const char **source);
#endif
