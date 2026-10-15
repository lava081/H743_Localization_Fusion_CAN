#ifndef FUSION_PIPELINE_H
#define FUSION_PIPELINE_H
#include "fusion_types.h"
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
  uint8_t heading_alignment_source; /* 0 none, 1 dual antenna, 2 straight-motion course, 3 provisional IMU */
  fusion_position_source_t position_source;
  uint32_t dr_age_ms, aiding_age_ms, rejected_gnss, rejected_heading, time_gaps, reanchors;
  float dr_distance_m;
  double origin_latitude_deg, origin_longitude_deg;
} fusion_nav_diag_t;

void fusion_pipeline_init(void);
void fusion_pipeline_set_wheel_speed(const WheelSpeedData *wheel_speed);
void fusion_pipeline_step_100hz(uint32_t now_ms);
void fusion_pipeline_set_faults(uint32_t faults);
const fusion_frame_t *fusion_pipeline_output(void);
const fusion_nav_diag_t *fusion_navigation_diag(void);
void fusion_heading_diag(float *imu_deg, float *dual_deg, uint8_t *valid,
                         uint8_t *carr, uint32_t *age_ms, float *error_deg,
                         float *fused_deg, const char **source);
#endif
