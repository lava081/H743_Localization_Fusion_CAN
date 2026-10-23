#ifndef PPS_TIME_H
#define PPS_TIME_H
#include <stddef.h>
#include <stdint.h>
#define PPS_TIME_TEXT_CAPACITY 512U
#define PPS_TIME_FRESH_MS 1500U
/* Single capture ISR writer; the main loop masks IRQs around snapshots. */
typedef struct {
  uint32_t count, tick_ms, capture_us, period_us, period_ms;
  uint32_t overcapture, period_reject, irq_delay_us, init_count;
  uint8_t seen, fresh, period_ok, timer_ready;
} pps_time_state_t;
typedef struct {
  pps_time_state_t state;
  uint32_t ts, timer_now_us, age_ms;
  uint8_t period_valid;
} pps_time_snapshot_t;
int pps_time_extend_capture(uint32_t high,uint32_t capture,uint32_t now,uint64_t *extended);
void pps_time_init(volatile pps_time_state_t *state, uint32_t init_count);
void pps_time_capture(volatile pps_time_state_t *state, uint32_t tick_ms,
                      uint32_t capture_us, uint32_t timer_now_us, uint8_t overcapture);
void pps_time_snapshot(volatile pps_time_state_t *state, uint32_t now_ms,
                       uint32_t timer_now_us, pps_time_snapshot_t *out);
int pps_time_format(char *line, size_t capacity, const pps_time_snapshot_t *snapshot);
#endif
