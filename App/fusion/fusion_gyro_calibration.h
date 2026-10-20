#ifndef FUSION_GYRO_CALIBRATION_H
#define FUSION_GYRO_CALIBRATION_H
#include <stdint.h>

/* Fixed-size, receiver-epoch observer. No wheel distance, Euler yaw, dynamic
 * allocation, I/O or angle-offset calibration is used here. */
#define FUSION_GYRO_CAL_WINDOW 16U
typedef struct {
  float raw_rate, reference_rate;
  uint32_t elapsed_ms, epoch_ms;
} fusion_gyro_interval_t;
typedef struct {
  fusion_gyro_interval_t intervals[FUSION_GYRO_CAL_WINDOW];
  float scale, bias_dps, previous_raw_deg, previous_heading_deg;
  float candidate_scale, candidate_bias_dps, residual_rms_dps;
  float previous_raw_rate, previous_reference_rate;
  uint32_t previous_ms, previous_baseline_mm, updates, rejected;
  uint8_t count, cursor, have_epoch, calibrated, have_rate, stable_intervals;
} fusion_gyro_calibration_t;
void fusion_gyro_calibration_init(fusion_gyro_calibration_t *s);
void fusion_gyro_calibration_break(fusion_gyro_calibration_t *s);
float fusion_gyro_calibration_rate(const fusion_gyro_calibration_t *s, float raw_rate_dps);
void fusion_gyro_calibration_observe(fusion_gyro_calibration_t *s, uint32_t epoch_ms,
                                    float raw_motion_deg, float heading_deg,
                                    uint32_t baseline_mm, uint32_t accuracy_1e5deg,
                                    uint8_t fixed, uint8_t usable);
#endif
