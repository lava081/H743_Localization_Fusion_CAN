#ifndef FUSION_TYPES_H
#define FUSION_TYPES_H
#include <stdbool.h>
#include <stdint.h>
#include "fusion_timing.h"
typedef uint64_t (*sensor_clock_fn_t)(void);
typedef enum { SENSOR_OFFLINE=0, SENSOR_ONLINE, SENSOR_TIMEOUT, SENSOR_ERROR } sensor_state_t;
typedef struct {
  uint32_t timestamp_ms;
  uint32_t raw_timestamp_ms;
  uint32_t quaternion_timestamp_ms;
  uint32_t euler_timestamp_ms;
  uint32_t source_epoch;
  uint64_t raw_sequence,euler_sequence;
  uint64_t raw_receive_tick_us,euler_receive_tick_us;
  uint8_t raw_receive_time_valid,euler_receive_time_valid;
  float accel_mps2[3];
  float gyro_rps[3];
  float mag_ut[3];
  float quaternion_wxyz[4];
  float euler_rad[3];
  bool raw_valid;
  bool quaternion_valid;
  bool euler_valid;
  sensor_state_t state;
} imu_sample_t;
typedef struct { imu_sample_t sample; sensor_state_t state; } imu_state_t;
typedef struct {
  uint32_t timestamp_ms;
  uint32_t source_epoch,itow_ms;
  uint64_t source_sequence,receive_tick_us;
  uint8_t receive_time_valid;
  double latitude_deg, longitude_deg;
  float height_m;
  double ellipsoid_height_m; /* Raw NAV-PVT height, distinct from business hMSL. */
  float horizontal_accuracy_m, vertical_accuracy_m;
  float heading_deg, ground_speed_mps; float velocity_accuracy_mps;
  float velocity_north_mps, velocity_east_mps, velocity_down_mps;
  uint8_t ground_speed_valid, velocity_vector_valid, rtk_status, position_observed;
  sensor_state_t state;
} gnss_sample_t;
typedef struct { uint32_t timestamp_ms; float left_mps, right_mps, linear_mps, angular_rps; sensor_state_t state; fusion_input_time_t timing; } wheel_sample_t;
typedef struct { uint32_t timestamp_ms; imu_sample_t imu; gnss_sample_t gnss_a, gnss_b; wheel_sample_t wheels; uint32_t fault_bits; } fusion_frame_t;
#endif
