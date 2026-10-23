#include "pps_time.h"
#include <stdio.h>
int pps_time_extend_capture(uint32_t high,uint32_t capture,uint32_t now,uint64_t *out)
{
  if(!out || (capture>now && !high))return 0;
  uint32_t edge_high=high-(capture>now?1U:0U);
  *out=((uint64_t)edge_high<<32)|capture;return 1;
}
void pps_time_init(volatile pps_time_state_t *s, uint32_t init_count)
{
  *s = (pps_time_state_t){0};
  s->init_count = init_count;
}
void pps_time_capture(volatile pps_time_state_t *s, uint32_t tick,
                      uint32_t capture, uint32_t now_us, uint8_t overcapture)
{
  uint32_t ms = tick - s->tick_ms, us = capture - s->capture_us;
  uint32_t delay = now_us - capture;
  /* Both clocks must agree: a long gap cannot alias a 32-bit 1MHz wrap into
   * a plausible second. Overcapture means event multiplicity is unknown. */
  uint8_t good = s->seen && ms >= 900U && ms <= 1100U &&
      us >= 900000U && us <= 1100000U && !overcapture &&
      delay <= 1500U && s->irq_delay_us <= 1500U;
  s->period_us = s->seen ? us : 0U;
  s->period_ms = s->seen ? ms : 0U;
  if (s->seen && !good) s->period_reject++;
  if (overcapture) s->overcapture++;
  s->count++;
  s->tick_ms = tick; s->capture_us = capture; s->irq_delay_us = delay;
  s->period_ok = good; s->seen = 1U; s->fresh = delay <= 1500000U;
}
void pps_time_snapshot(volatile pps_time_state_t *s, uint32_t now,
                       uint32_t timer_now, pps_time_snapshot_t *out)
{
  uint32_t age = s->seen ? now - s->tick_ms : UINT32_MAX;
  /* Once stale, stay stale until another capture, including after tick wrap. */
  if (age > PPS_TIME_FRESH_MS || timer_now - s->capture_us > 1500000U)
    s->fresh = 0U;
  out->state = *s;
  out->ts = now; out->timer_now_us = timer_now; out->age_ms = age;
  out->period_valid = s->timer_ready && s->fresh && s->period_ok;
}
int pps_time_format(char *line, size_t capacity, const pps_time_snapshot_t *p)
{
  if (!line || !p || !capacity) return -1;
  const pps_time_state_t *s = &p->state;
  int n = snprintf(line, capacity,
      "TIME_DIAG,ts=%lu,pps_count=%lu,pps_tick_ms=%lu,pps_age_ms=%lu,period_ms=%lu,period_valid=%u,capture_mode=tim2_ch1,source=gps_pps,utc_valid=0,protocol=1,pps_capture_us=%lu,timer_hz=1000000,timer_now_us=%lu,period_us=%lu,pps_seen=%u,pps_fresh=%u,overcapture=%lu,period_reject=%lu,timer_ready=%u,init_count=%lu,pps_irq_delay_us=%lu\r\n",
      (unsigned long)p->ts, (unsigned long)s->count, (unsigned long)s->tick_ms,
      (unsigned long)p->age_ms, (unsigned long)s->period_ms, (unsigned)p->period_valid,
      (unsigned long)s->capture_us, (unsigned long)p->timer_now_us,
      (unsigned long)s->period_us, (unsigned)s->seen, (unsigned)(s->timer_ready && s->fresh),
      (unsigned long)s->overcapture, (unsigned long)s->period_reject,
      (unsigned)s->timer_ready, (unsigned long)s->init_count, (unsigned long)s->irq_delay_us);
  return n > 0 && (size_t)n < capacity ? n : -1;
}
