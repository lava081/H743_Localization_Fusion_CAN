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
  slot->kind=kind;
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
}
void runtime_tx_mark_started(runtime_tx_queue_t *q)
{ if (q && q->count) q->in_flight=1U; }
const runtime_tx_slot_t *runtime_tx_front(runtime_tx_queue_t *q, uint32_t now)
{
  /* At most four stale slots per call; never call while a slot is in flight. */
  while (q->count) {
    const runtime_tx_slot_t *s = &q->slots[q->tail];
    uint32_t age = now - s->enqueued_ms;
    if (age <= RUNTIME_TX_MAX_AGE_MS) {
      if (age > q->max_start_age_ms) q->max_start_age_ms = age;
      return s;
    }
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
  if(!success)report_lost(q,&q->slots[q->tail]);
  q->in_flight=0U;
  q->tail = (uint8_t)((q->tail + 1U) % RUNTIME_TX_SLOTS);
  q->count--;
  if (success) q->completed++; else q->errors++;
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

uint32_t runtime_rx_batch(uint32_t produced,uint32_t *consumed,uint64_t before,
  uint64_t after,uint64_t *previous,uint8_t *seen,uint16_t capacity,uint16_t budget,
  uint32_t *overruns,uint32_t *budget_hits)
{
  uint32_t count=produced-*consumed;
  if(count>=capacity || after<before || after-before>=RUNTIME_RX_MAX_POLL_GAP_US || (*seen &&
     (before<*previous || after-*previous>=RUNTIME_RX_MAX_POLL_GAP_US))) {
    *consumed=produced;count=0;(*overruns)++;
  }
  *seen=1;*previous=before;
  if(count>budget){count=budget;(*budget_hits)++;}
  return count;
}

int runtime_rx_copy_valid(uint32_t after,uint32_t start,uint16_t capacity)
{return capacity && (uint32_t)(after-start)<capacity;}
