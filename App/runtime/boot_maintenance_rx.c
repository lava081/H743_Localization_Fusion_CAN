#include "boot_maintenance_rx.h"
#include <limits.h>

/* 1Mbaud / 10 bits = 100000B/s; use 3/4 of one ring period. Arithmetic is
 * widened before multiplication, and one measured interval stays <2^31. */
static uint32_t guard(uint32_t hz,uint16_t capacity)
{
  uint64_t value=(uint64_t)hz*capacity*3U/UINT64_C(400000);
  return value && value<UINT32_C(0x80000000)?(uint32_t)value:0U;
}
static void count(uint32_t *p){if(*p<UINT32_MAX)(*p)++;}
static uint16_t discard(boot_maintenance_rx_t *s,uint32_t produced,uint32_t *consumed,
  uint32_t after,uint32_t now,uint32_t hz,uint8_t valid,uint16_t capacity,uint32_t reason)
{
  if(consumed)*consumed=produced;
  s->last_reason=reason;s->resyncs++;count(&s->drops);s->offered=0;s->copy_valid=0;
  s->last_cycles=after;s->last_ms=now;s->last_produced=produced;
  s->clock_hz=hz;s->capacity=capacity;s->guard_cycles=guard(hz,capacity);
  s->anchored=valid && s->guard_cycles!=0;
  return 0;
}
void boot_maintenance_rx_reset(boot_maintenance_rx_t *s)
{
  if(!s)return;
  if(s->anchored || s->copy_valid)s->resyncs++;
  s->anchored=s->copy_valid=0;s->offered=0;
}
uint16_t boot_maintenance_rx_batch(boot_maintenance_rx_t *s,uint32_t produced,
  uint32_t *consumed,uint32_t before,uint32_t after,uint32_t now,uint32_t hz,
  uint8_t valid,uint16_t capacity,uint16_t budget)
{
  if(!s)return 0;
  uint32_t g=guard(hz,capacity),reason=0;
  uint32_t available=consumed?produced-*consumed:0;
  s->copy_valid=0;s->offered=0;
  if(!consumed || !capacity || !budget || budget>BOOT_MAINTENANCE_RX_MAX_BATCH || !g)
    reason|=BOOT_MAINT_RX_ARGUMENT;
  if(!valid)reason|=BOOT_MAINT_RX_DWT;
  if(!s->anchored)reason|=BOOT_MAINT_RX_FIRST;
  else {
    if(hz!=s->clock_hz || capacity!=s->capacity)reason|=BOOT_MAINT_RX_CLOCK;
    if(before<s->last_cycles || after<before || now<s->last_ms || produced<s->last_produced)
      reason|=BOOT_MAINT_RX_WRAP;
    if((uint32_t)(after-s->last_cycles)>=g ||
        (uint64_t)(uint32_t)(now-s->last_ms)*hz>=(uint64_t)g*1000U)reason|=BOOT_MAINT_RX_GAP;
    if(available && (after==before || after==s->last_cycles))reason|=BOOT_MAINT_RX_STOPPED;
  }
  if(after<before)reason|=BOOT_MAINT_RX_WRAP;
  if((uint32_t)(after-before)>=g)reason|=BOOT_MAINT_RX_GAP;
  if(capacity && available>=capacity)reason|=BOOT_MAINT_RX_CAPACITY;
  if(reason)return discard(s,produced,consumed,after,now,hz,valid,capacity,reason);
  s->last_cycles=after;s->last_ms=now;s->last_produced=produced;
  s->offered=(uint16_t)(available>budget?budget:available);
  return s->offered;
}
int boot_maintenance_rx_copy_safe(boot_maintenance_rx_t *s,uint32_t produced,
  uint32_t start,uint32_t *consumed,uint32_t before,uint32_t after,uint32_t now,
  uint32_t hz,uint8_t valid,uint16_t capacity)
{
  if(!s)return 0;
  uint32_t reason=0,g=guard(hz,capacity);s->copy_valid=0;
  if(!consumed || !s->anchored || !s->offered || !capacity || !g)reason|=BOOT_MAINT_RX_ARGUMENT;
  if(!valid)reason|=BOOT_MAINT_RX_DWT;
  if(hz!=s->clock_hz || capacity!=s->capacity)reason|=BOOT_MAINT_RX_CLOCK;
  if(after<before || after<s->last_cycles || now<s->last_ms || produced<start || produced<s->last_produced)
    reason|=BOOT_MAINT_RX_WRAP;
  if(after==before)reason|=BOOT_MAINT_RX_STOPPED;
  if((uint32_t)(after-before)>=g ||
      (uint32_t)(after-s->last_cycles)>=g ||
      (uint64_t)(uint32_t)(now-s->last_ms)*hz>=(uint64_t)g*1000U)reason|=BOOT_MAINT_RX_GAP;
  if(capacity && (uint32_t)(produced-start)>=capacity)reason|=BOOT_MAINT_RX_CAPACITY;
  if((uint32_t)(produced-start)<s->offered)reason|=BOOT_MAINT_RX_COPY;
  if(consumed && *consumed!=start)reason|=BOOT_MAINT_RX_COPY;
  if(reason) {
    (void)discard(s,produced,consumed,after,now,hz,valid,capacity,reason|BOOT_MAINT_RX_COPY);return 0;
  }
  s->copy_valid=1;return 1;
}
uint16_t boot_maintenance_rx_feed(boot_maintenance_rx_t *s,wire_v3_stream_t *stream,
  app_boot_enter_t *enter,const uint8_t *bytes,uint16_t n,const uint8_t boot[16],
  uint8_t boot_valid,uint32_t now)
{
  if(!s)return 0;
  uint8_t ticket=s->copy_valid;s->copy_valid=0;
  if(!stream || !enter || !bytes || !ticket || n>s->offered ||
      n>BOOT_MAINTENANCE_RX_MAX_BATCH)return 0;
  uint16_t maintenance=0;
  for(uint16_t i=0;i<n;i++) {
    wire_v3_frame_t frame;
    if(!wire_v3_stream_feed_bounded(stream,bytes[i],126U,&frame))continue;
    if(frame.header.kind!=WIRE_KIND_BOOT_ENTER_REQ) {count(&s->other_frames);continue;}
    maintenance++;count(&s->maintenance_frames);
    (void)app_boot_enter_consume(enter,&frame,boot,boot_valid,now);
  }
  return maintenance;
}
