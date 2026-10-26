#include "runtime_budget.h"
#include <string.h>

int runtime_cycle_sample_valid(uint32_t cycles, uint32_t elapsed_ms, uint32_t core_hz)
{
  /* SWD attachment can reset CYCCNT mid-operation. Cross-check with SysTick;
   * two ticks cover read order and millisecond quantization. */
  if (!core_hz) return 0;
  return (uint64_t)cycles <= ((uint64_t)elapsed_ms+2U)*core_hz/1000U;
}

int runtime_due(uint32_t now, uint32_t *next, uint32_t period, uint32_t *skipped)
{
  if (!next || !period || period > INT32_MAX || (int32_t)(now - *next) < 0) return 0;
  uint32_t missed = (uint32_t)(now - *next) / period;
  *next += (missed + 1U) * period;
  if (skipped) *skipped += missed;
  return 1;
}
void runtime_report_roll_due(uint32_t now,uint32_t *next,uint32_t period,uint32_t *skipped)
{
 if(!next||!period||period>INT32_MAX||(int32_t)(now-*next)<0)return;
 uint32_t missed=(now-*next)/period;
 *next+=missed*period;if(skipped)*skipped+=missed;
}
uint16_t runtime_dma_position(uint32_t remaining, uint16_t capacity)
{
  if (!capacity || remaining > capacity) return 0U;
  /* NDTR==0 is the same index as the next circular reload, never capacity. */
  return (uint16_t)((capacity - remaining) % capacity);
}
uint32_t runtime_dma_total(uint32_t turns, uint32_t remaining, uint16_t capacity, int tc_pending)
{
  if (!capacity || remaining>capacity) return turns*capacity;
  /* At NDTR==0, terminal bytes belong to the completed cycle. After reload,
   * pending TC means the IRQ has not yet incremented the software turn count. */
  if (tc_pending && remaining) turns++;
  return turns*capacity+(capacity-remaining);
}
void runtime_tx_init(runtime_tx_queue_t *q, uint32_t now)
{
  memset(q, 0, sizeof(*q));
  q->credit_ms = now;
  q->credit_millibytes = RUNTIME_TX_BURST_BYTES * 1000U;
}
void runtime_tx_watch_report(runtime_tx_queue_t *q,uint8_t kind,runtime_report_tracker_t *tracker)
{ q->tracked_report_kind=kind;q->report_tracker=tracker; }
static void report_lost(runtime_tx_queue_t *q,const runtime_tx_slot_t *slot)
{
  /* Admission is not delivery. A later expiry/error/purge must re-arm the
   * latest-only retry, while its original100ms attempt spacing remains. */
  if(q->report_tracker && slot->kind==q->tracked_report_kind)
    q->report_tracker->accepted=0;
}
int runtime_tx_push(runtime_tx_queue_t *q,const void *data,size_t length,uint32_t now,int localization)
{ return runtime_tx_push_tagged(q,data,length,now,localization,0); }
int runtime_tx_push_tagged(runtime_tx_queue_t *q,const void *data,size_t length,uint32_t now,int localization,uint8_t kind)
{
  if (!data || !length || length > RUNTIME_TX_MAX_BYTES) { q->invalid_drops++; return 0; }
  uint32_t elapsed = now - q->credit_ms;
  uint64_t credit = q->credit_millibytes + (uint64_t)elapsed * RUNTIME_UART_BYTES_PER_SECOND;
  uint32_t maximum = RUNTIME_TX_BURST_BYTES * 1000U;
  q->credit_millibytes = credit > maximum ? maximum : (uint32_t)credit;
  q->credit_ms = now;
  uint32_t required = (uint32_t)length * 1000U;
  if (!localization) required += RUNTIME_LOCALIZATION_RESERVE_BYTES * 1000U;
  if (q->credit_millibytes < required) { q->rate_drops++; return 0; }
  if (q->count == RUNTIME_TX_SLOTS || (!localization && q->count >= RUNTIME_TX_SLOTS-1U)) { q->full_drops++; return 0; }
  runtime_tx_slot_t *slot = &q->slots[q->head];
  memcpy(slot->data, data, length);
  slot->length = (uint16_t)length;
  slot->kind=kind;slot->group=0;slot->prefix_kind=0;
  slot->enqueued_ms = now;
  q->head = (uint8_t)((q->head + 1U) % RUNTIME_TX_SLOTS);
  q->count++;
  q->accepted++;
  q->credit_millibytes -= (uint32_t)length * 1000U;
  return 1;
}
int runtime_tx_push_urgent(runtime_tx_queue_t *q,const void *data,size_t length,uint32_t now)
{ return runtime_tx_push_urgent_tagged(q,data,length,now,0); }
int runtime_tx_push_urgent_tagged(runtime_tx_queue_t *q,const void *data,size_t length,uint32_t now,uint8_t kind)
{
  /* Admission first. At most three fixed-size slot copies, outside IRQs.
   * Never move the slot that HAL is currently transmitting. */
  if (!runtime_tx_push_tagged(q,data,length,now,0,kind)) return 0;
  unsigned from=(q->head+RUNTIME_TX_SLOTS-1U)%RUNTIME_TX_SLOTS;
  unsigned target=(q->tail+(q->in_flight?1U:0U))%RUNTIME_TX_SLOTS;
  runtime_tx_slot_t inserted=q->slots[from];
  for (unsigned i=0;i<RUNTIME_TX_SLOTS-1U && from!=target;++i) {
    unsigned previous=(from+RUNTIME_TX_SLOTS-1U)%RUNTIME_TX_SLOTS;
    q->slots[from]=q->slots[previous];from=previous;
  }
  q->slots[target]=inserted;
  return 1;
}
void runtime_tx_purge_pending(runtime_tx_queue_t *q)
{
  uint8_t keep=q->in_flight && q->count?1U:0U;
  for(unsigned i=keep;i<q->count;i++)report_lost(q,&q->slots[(q->tail+i)%RUNTIME_TX_SLOTS]);
  q->stale_drops+=q->count-keep;q->count=keep;
  q->head=(q->tail+keep)%RUNTIME_TX_SLOTS;
  if(!keep)q->active_group=0;
}
void runtime_tx_mark_started(runtime_tx_queue_t *q)
{ if (q && q->count) { q->in_flight=1U; if(q->slots[q->tail].group)q->active_group=q->slots[q->tail].group; } }
const runtime_tx_slot_t *runtime_tx_front(runtime_tx_queue_t *q, uint32_t now)
{
  /* At most four stale slots per call; never call while a slot is in flight. */
  while (q->count) {
    const runtime_tx_slot_t *s = &q->slots[q->tail];
    uint32_t age = now - s->enqueued_ms;
    if (q->in_flight || (s->group && s->group==q->active_group) ||
        age < (s->group ? 50U : RUNTIME_TX_MAX_AGE_MS+1U)) {
      if (age > q->max_start_age_ms) q->max_start_age_ms = age;
      return s;
    }
    /* Before LOC starts all three slots share the frozen birth time, so
     * this loop expires the entire generation without exposing a partial. */
    report_lost(q,s);
    q->tail = (uint8_t)((q->tail + 1U) % RUNTIME_TX_SLOTS);
    q->count--;
    q->stale_drops++;
  }
  return NULL;
}
void runtime_tx_complete(runtime_tx_queue_t *q, int success)
{
  if (!q->count) return;
  uint8_t group=q->slots[q->tail].group;
  if(!success)report_lost(q,&q->slots[q->tail]);
  q->in_flight=0U;
  q->tail = (uint8_t)((q->tail + 1U) % RUNTIME_TX_SLOTS);
  q->count--;
  if (success) q->completed++; else q->errors++;
  /* Hardware failure of LOC/TIMED must never emit an orphan remainder.
   * Priority insertion can interleave independent frames, so compact bounded
   * pending slots while leaving their order intact. No IRQ owns this queue. */
  if(!success && group) {
    unsigned kept=0, original=q->count;
    for(unsigned i=0;i<original;i++) {
      unsigned from=(q->tail+i)%RUNTIME_TX_SLOTS;
      if(q->slots[from].group==group){q->stale_drops++;continue;}
      unsigned to=(q->tail+kept++)%RUNTIME_TX_SLOTS;
      if(to!=from)q->slots[to]=q->slots[from];
    }
    q->count=(uint8_t)kept;q->head=(q->tail+kept)%RUNTIME_TX_SLOTS;
    q->active_group=0;
  }
  /* A completed generation must release its identity even while independent
   * diagnostics remain queued. Otherwise an 8-bit group-id wrap under long
   * congestion could protect a later generation before its LOC starts. */
  if(q->active_group) {
    unsigned remaining=0;
    for(unsigned i=0;i<q->count;i++)
      if(q->slots[(q->tail+i)%RUNTIME_TX_SLOTS].group==q->active_group)remaining=1;
    if(!remaining)q->active_group=0;
  }
}
int runtime_report_due(const runtime_report_tracker_t *t,uint32_t now,uint64_t sequence)
{
  if(t->attempted && (uint32_t)(now-t->last_attempt_ms)<100U)return 0;
  return !t->accepted || t->accepted_sequence!=sequence ||
    (uint32_t)(now-t->last_attempt_ms)>=1000U;
}
void runtime_report_attempt(runtime_report_tracker_t *t,uint32_t now,uint64_t sequence,int accepted)
{
  t->last_attempt_ms=now;t->attempted=1;
  if(accepted){t->accepted=1;t->accepted_sequence=sequence;}
}

uint64_t runtime_rx_guard_us(uint16_t capacity)
{return UINT64_C(10000000)*capacity*RUNTIME_RX_GUARD_NUMERATOR/
 ((uint64_t)RUNTIME_UART_BAUD*RUNTIME_RX_GUARD_DENOMINATOR);}
void runtime_rx_record(runtime_rx_diagnostics_t *d,uint32_t reason,uint32_t unread,uint64_t before,uint64_t after)
{
 if(!d)return;
 d->events++;d->capacity+=(reason&RUNTIME_RX_CAPACITY)!=0;
 d->clock_reversal+=(reason&RUNTIME_RX_CLOCK)!=0;
 d->snapshot_gap+=(reason&RUNTIME_RX_SNAPSHOT_GAP)!=0;
 d->poll_gap+=(reason&RUNTIME_RX_POLL_GAP)!=0;
 d->copy_unsafe+=(reason&RUNTIME_RX_COPY_UNSAFE)!=0;
 d->unstable+=(reason&RUNTIME_RX_SNAPSHOT_UNSTABLE)!=0;
 if(!(reason&RUNTIME_RX_SNAPSHOT_UNSTABLE)){d->zero_delta_events+=unread==0;d->observed_unread+=unread;}
 d->last_reason=reason;d->last_unread=unread;
 d->last_before_us=before;d->last_after_us=after;
}
int runtime_dma_observation(uint32_t turns,uint32_t before,uint32_t remaining,
 uint32_t after,uint16_t capacity,uint32_t *produced)
{
 if(!produced||!capacity||remaining>capacity||before!=after)return 0;
 *produced=runtime_dma_total(turns,remaining,capacity,after!=0);return 1;
}
uint32_t runtime_rx_batch_diagnosed(uint32_t produced,uint32_t *consumed,uint64_t before,
 uint64_t after,uint64_t *previous,uint8_t *seen,uint16_t capacity,uint16_t budget,
 uint32_t *overruns,uint32_t *budget_hits,runtime_rx_diagnostics_t *diag)
{
 uint32_t count=produced-*consumed,reason=0;uint64_t guard=runtime_rx_guard_us(capacity);
 if(count>=capacity)reason|=RUNTIME_RX_CAPACITY;
 if(after<before||(*seen&&before<*previous))reason|=RUNTIME_RX_CLOCK;
 else {
  if(after-before>=guard)reason|=RUNTIME_RX_SNAPSHOT_GAP;
  if(*seen&&after-*previous>=guard)reason|=RUNTIME_RX_POLL_GAP;
 }
 if(reason){runtime_rx_record(diag,reason,count,before,after);*consumed=produced;count=0;(*overruns)++;}
 *seen=1;*previous=before;
 if(count>budget){count=budget;(*budget_hits)++;}
 return count;
}
uint32_t runtime_rx_batch(uint32_t produced,uint32_t *consumed,uint64_t before,
 uint64_t after,uint64_t *previous,uint8_t *seen,uint16_t capacity,uint16_t budget,
 uint32_t *overruns,uint32_t *budget_hits)
{return runtime_rx_batch_diagnosed(produced,consumed,before,after,previous,seen,capacity,budget,overruns,budget_hits,0);}
int runtime_rx_copy_valid(uint32_t after,uint32_t start,uint16_t capacity)
{return capacity && (uint32_t)(after-start)<capacity;}
int runtime_rx_copy_safe_limit(uint32_t after,uint32_t start,uint16_t capacity,
 uint64_t before_us,uint64_t after_us,uint64_t guard_us,runtime_rx_diagnostics_t *diag)
{
 uint32_t reason=0;
 if(!runtime_rx_copy_valid(after,start,capacity))reason|=RUNTIME_RX_CAPACITY|RUNTIME_RX_COPY_UNSAFE;
 if(after_us<before_us)reason|=RUNTIME_RX_CLOCK|RUNTIME_RX_COPY_UNSAFE;
 else if(after_us-before_us>=guard_us)reason|=RUNTIME_RX_SNAPSHOT_GAP|RUNTIME_RX_COPY_UNSAFE;
 if(reason)runtime_rx_record(diag,reason,after-start,before_us,after_us);
 return !reason;
}

int runtime_rx_copy_safe(uint32_t after,uint32_t start,uint16_t capacity,
 uint64_t before_us,uint64_t after_us,runtime_rx_diagnostics_t *diag)
{return runtime_rx_copy_safe_limit(after,start,capacity,before_us,after_us,runtime_rx_guard_us(capacity),diag);}

int runtime_tx_try_batch(runtime_tx_queue_t *q,const runtime_tx_item_t *items,size_t count,uint32_t now,int priority)
{
 if(!q||!items||!count||count>RUNTIME_TX_SLOTS||(priority&&count!=1U))return 0;
 uint32_t bytes=0;
 for(size_t i=0;i<count;i++){
  if(!items[i].data||!items[i].length||items[i].length>RUNTIME_TX_MAX_BYTES){q->invalid_drops++;return 0;}
  bytes+=(uint32_t)items[i].length;
 }
 uint32_t elapsed=now-q->credit_ms;
 uint64_t credit=q->credit_millibytes+(uint64_t)elapsed*RUNTIME_UART_BYTES_PER_SECOND;
 uint32_t maximum=RUNTIME_TX_BURST_BYTES*1000U;
 q->credit_millibytes=credit>maximum?maximum:(uint32_t)credit;q->credit_ms=now;
 if(q->count+count>RUNTIME_TX_SLOTS||q->credit_millibytes<bytes*1000U)return 0;
 for(size_t i=0;i<count;i++){
  runtime_tx_slot_t *slot=&q->slots[q->head];
  memcpy(slot->data,items[i].data,items[i].length);slot->length=(uint16_t)items[i].length;
  slot->kind=items[i].kind;slot->group=items[i].group;slot->prefix_kind=0;slot->enqueued_ms=now;
  q->head=(uint8_t)((q->head+1U)%RUNTIME_TX_SLOTS);q->count++;q->accepted++;
 }
 q->credit_millibytes-=bytes*1000U;
 if(priority){
  unsigned from=(q->head+RUNTIME_TX_SLOTS-1U)%RUNTIME_TX_SLOTS;
  unsigned target=(q->tail+(q->in_flight?1U:0U))%RUNTIME_TX_SLOTS;
  runtime_tx_slot_t inserted=q->slots[from];
  for(unsigned i=0;i<RUNTIME_TX_SLOTS-1U&&from!=target;i++){
   unsigned previous=(from+RUNTIME_TX_SLOTS-1U)%RUNTIME_TX_SLOTS;
   q->slots[from]=q->slots[previous];from=previous;
  }
  q->slots[target]=inserted;
 }
 return 1;
}

/* Readiness polling is not a generated/dropped attempt. Refill credit before
 * generation so diagnostics retain their nominal due until a slot is free. */
int runtime_tx_report_ready(runtime_tx_queue_t *q,size_t bytes,uint32_t now)
{
 /* A caller may retain an earlier loop tick after a nested TX pump. Do not
  * turn a small backwards timestamp into UINT32_MAX milliseconds of credit. */
 if((int32_t)(now-q->credit_ms)<0)return 0;
 uint32_t elapsed=now-q->credit_ms;
 uint64_t credit=q->credit_millibytes+(uint64_t)elapsed*RUNTIME_UART_BYTES_PER_SECOND;
 q->credit_millibytes=credit>RUNTIME_TX_BURST_BYTES*1000U?RUNTIME_TX_BURST_BYTES*1000U:(uint32_t)credit;
 q->credit_ms=now;
 return bytes && bytes<=RUNTIME_TX_MAX_BYTES && q->count<RUNTIME_TX_SLOTS-1U &&
  q->credit_millibytes>=(bytes+RUNTIME_LOCALIZATION_RESERVE_BYTES)*1000U;
}
