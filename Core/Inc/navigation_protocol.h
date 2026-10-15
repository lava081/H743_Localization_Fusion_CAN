#ifndef NAVIGATION_PROTOCOL_H
#define NAVIGATION_PROTOCOL_H
#include "yb_mra02.h"
#include "zed_f9p.h"
typedef void (*navigation_tx_fn)(const char *, uint16_t);
void navigation_emit(uint32_t t_ms, const imu_sample_t *imu, const zed_f9p_stats_t *a, const zed_f9p_stats_t *b, navigation_tx_fn tx);
uint32_t wheel_left_pulses(void); uint32_t wheel_right_pulses(void); uint32_t wheel_left_rate(void); uint32_t wheel_right_rate(void);
#endif
