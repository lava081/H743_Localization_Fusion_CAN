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
  /* Observation admission is independent of convergence of the estimate.
   * These are software integrity policies, never a ground-truth error bound. */
  uint8_t gnss_observation_admitted, position_reference_converged;
  float position_reference_residual_m;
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

/* Fixed small diagnostic of the last completed fusion evaluation. Called
 * only from the same serial main loop as fusion; no ISR or concurrent caller.
 * Receive ticks are packet-validation events, not physical sample timestamps. */
typedef struct {
  uint32_t timestamp_ms, source_epoch, counter_epoch, raw_timestamp_ms, euler_timestamp_ms;
  uint64_t pose_sequence, evaluation_tick_us, raw_sequence, euler_sequence;
  uint64_t raw_receive_tick_us, euler_receive_tick_us;
  uint8_t evaluation_time_valid, raw_valid, euler_valid;
  uint8_t raw_receive_time_valid, euler_receive_time_valid, static_yaw_hold;
  float gyro_rps[3], euler_rad[3];
  float raw_compass_rate_dps, corrected_rate_dps, propagation_step_deg;
  double raw_turn_total_deg, corrected_turn_total_deg;
  /* Observer state after this evaluation, applied to the NEXT rate sample. */
  float observer_scale, observer_bias_dps;
  float observer_candidate_scale, observer_candidate_bias_dps, observer_residual_rms_dps;
  uint32_t observer_updates, observer_rejected;
  uint8_t observer_calibrated, observer_count, observer_stable_intervals;
} fusion_heading_observation_t;
void fusion_heading_observation(fusion_heading_observation_t *snapshot);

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
