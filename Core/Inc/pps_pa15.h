#ifndef PPS_PA15_H
#define PPS_PA15_H
#include "pps_time.h"
void pps_pa15_init(void);
void pps_pa15_irq(void);
void pps_pa15_snapshot(pps_time_snapshot_t *out);
/* 1 MHz free-running TIM2, extended across its 32-bit rollover. This is an
 * MCU counter event time, never a GNSS second or sensor acquisition time. */
uint64_t pps_pa15_clock_us(void);
uint8_t pps_pa15_clock_ready(void);
typedef struct {
  uint64_t capture_tick_us;
  uint32_t sequence,overcapture;
  uint8_t event_valid;
} pps_pa15_event_t;
void pps_pa15_event_snapshot(pps_pa15_event_t *);
#endif
