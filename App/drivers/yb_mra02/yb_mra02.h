#ifndef YB_MRA02_H
#define YB_MRA02_H

#include "fusion_types.h"
#include <stdint.h>

typedef struct {
  uint32_t rx_byte_count;
  uint32_t valid_frame_count;
  uint32_t raw_frame_count;
  uint32_t quaternion_frame_count;
  uint32_t euler_frame_count;
  uint32_t checksum_error_count;
  uint32_t length_error_count;
  uint32_t unsupported_frame_count;
  uint32_t dropped_frame_estimate;
  uint32_t timeout_count;
  uint32_t value_error_count;
  uint32_t partial_timeout_count;
} yb_mra02_stats_t;
typedef struct {
  imu_sample_t sample;
  yb_mra02_stats_t stats;
  uint8_t parser_state;
  uint8_t frame[64];
  uint8_t frame_length;
  uint8_t frame_index;
  uint8_t expected_type;
  uint8_t checksum;
  uint32_t last_valid_ms;
  uint32_t last_byte_ms;
} yb_mra02_context_t;
extern yb_mra02_context_t imu1_context;
extern yb_mra02_context_t imu2_context;
extern imu_state_t imu1_state;
extern imu_state_t imu2_state;

void yb_mra02_init(void);
void yb_mra02_set_clock(sensor_clock_fn_t clock);
void yb_mra02_rx_byte(uint8_t byte, uint32_t now_ms);
void yb_mra02_poll(uint32_t now_ms);
const imu_sample_t *yb_mra02_latest(void);
const yb_mra02_stats_t *yb_mra02_stats(void);
void yb_mra02_context_init(yb_mra02_context_t *context);
void yb_mra02_parse_byte(yb_mra02_context_t *context, uint8_t byte, uint32_t now_ms);
void yb_mra02_context_poll(yb_mra02_context_t *context, uint32_t now_ms);
const imu_sample_t *yb_mra02_get_state(const yb_mra02_context_t *context);
const yb_mra02_stats_t *yb_mra02_get_stats(const yb_mra02_context_t *context);

#endif
