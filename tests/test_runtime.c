#include "runtime_budget.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
  assert(runtime_cycle_sample_valid(40000,0,400000000));
  assert(runtime_cycle_sample_valid(800000,0,400000000));
  assert(!runtime_cycle_sample_valid(4000000000U,0,400000000));
  assert(!runtime_cycle_sample_valid(1,0,0));
  uint32_t next = 10U, skipped = 0U;
  assert(!runtime_due(9, &next, 10, &skipped));
  assert(runtime_due(10, &next, 10, &skipped) && next == 20 && skipped == 0);
  assert(runtime_due(105, &next, 10, &skipped) && next == 110 && skipped == 8);
  assert(!runtime_due(105, &next, 10, &skipped));
  next = UINT32_MAX - 4U;
  assert(runtime_due(5, &next, 10, &skipped) && next == 15 && skipped == 9);
  assert(!runtime_due(5, &next, 0, &skipped));
  assert(runtime_dma_position(0, 1024) == 0);
  assert(runtime_dma_position(1024, 1024) == 0);
  assert(runtime_dma_position(1, 1024) == 1023);
  assert(runtime_dma_position(1025, 1024) == 0);
  assert(runtime_dma_total(0,6,256,0)==250);
  assert(runtime_dma_total(0,250,256,1)==262); /* reload before callback */
  assert(runtime_dma_total(1,250,256,0)==262); /* same bytes after callback */
  assert(runtime_dma_total(0,0,256,0)==256);
  assert(runtime_dma_total(0,0,256,1)==256);
  assert(runtime_dma_total(0,256,256,1)==256);
  static runtime_tx_queue_t q;
  uint8_t data[512]; memset(data, 0xa5, sizeof(data));
  runtime_tx_init(&q, 0);
  q.credit_millibytes=(512U+RUNTIME_LOCALIZATION_RESERVE_BYTES)*1000U; /* Exact room for one diagnostic and reserved pose. */
  assert(runtime_tx_push(&q, data, 512, 0, 0));
  assert(!runtime_tx_push(&q, data, 512, 0, 0)); /* reserve a localization */
  assert(runtime_tx_push(&q, data, 512, 0, 1));
  memset(data, 0, sizeof(data));
  assert(runtime_tx_front(&q, 100)->data[0] == 0xa5); /* immutable copy */
  runtime_tx_complete(&q, 1);
  assert(runtime_tx_front(&q, 151) == NULL && q.stale_drops == 1);
  assert(q.completed == 1 && q.rate_drops == 1);
  assert(!runtime_tx_push(&q, data, 1281, 200, 1) && q.invalid_drops == 1);
  runtime_tx_init(&q, UINT32_MAX - 10);
  for (int i=0; i<4; ++i) assert(runtime_tx_push(&q, data, 1, UINT32_MAX-10, 1));
  assert(!runtime_tx_push(&q, data, 1, 5, 1) && q.full_drops == 1);
  assert(runtime_tx_front(&q, 5) && q.max_start_age_ms == 16);
  runtime_tx_complete(&q, 0); assert(q.errors == 1);
  assert(runtime_tx_front(&q, 200) == NULL && q.stale_drops == 3);
  runtime_tx_init(&q,0);
  for(int i=0;i<3;++i)assert(runtime_tx_push(&q,data,1,0,0));
  assert(!runtime_tx_push(&q,data,1,0,0));
  assert(runtime_tx_push(&q,data,512,0,1)); /* queue slot reserved as well */
  runtime_tx_init(&q,0);
  uint8_t active=1,pending=2,urgent=3;
  assert(runtime_tx_push(&q,&active,1,0,1));
  const runtime_tx_slot_t *inflight=runtime_tx_front(&q,0);
  runtime_tx_mark_started(&q);
  assert(runtime_tx_push(&q,&pending,1,0,0));
  assert(runtime_tx_push_urgent_tagged(&q,&urgent,1,0,241));
  assert(inflight->data[0]==active); /* DMA/IT source must not move. */
  runtime_tx_complete(&q,1);
  assert(runtime_tx_front(&q,0)->data[0]==urgent && runtime_tx_front(&q,0)->kind==241);
  runtime_tx_complete(&q,1);
  assert(runtime_tx_front(&q,0)->data[0]==pending);
  runtime_tx_complete(&q,1);
  assert(runtime_tx_push(&q,&pending,1,0,0));
  assert(runtime_tx_push_urgent_tagged(&q,&urgent,1,0,241));
  assert(runtime_tx_front(&q,0)->data[0]==urgent && runtime_tx_front(&q,0)->kind==241);
  runtime_tx_complete(&q,1);
  assert(runtime_tx_front(&q,0)->data[0]==pending);
  runtime_tx_init(&q,0);
  assert(runtime_tx_push_tagged(&q,&active,1,0,1,2));runtime_tx_mark_started(&q);
  inflight=runtime_tx_front(&q,0);
  assert(runtime_tx_push_tagged(&q,&pending,1,0,0,3));runtime_tx_purge_pending(&q);
  assert(q.count==1 && inflight->data[0]==active && q.stale_drops==1);
  assert(runtime_tx_push_tagged(&q,&urgent,1,0,0,1));runtime_tx_complete(&q,1);
  assert(runtime_tx_front(&q,0)->kind==1);
  runtime_tx_complete(&q,1);runtime_tx_purge_pending(&q);assert(!q.count);
  /* 60s saturated producer: admitted bytes obey 90% line rate plus one burst. */
  runtime_tx_init(&q, 0); unsigned long admitted=0;
  for (uint32_t now=0; now<60000; ++now) {
    if (runtime_tx_push(&q, data, 512, now, 1)) { admitted+=512; runtime_tx_complete(&q,1); }
  }
  assert(admitted <= 60UL*RUNTIME_UART_BYTES_PER_SECOND + RUNTIME_TX_BURST_BYTES);
  puts("runtime: deadlines, wrap, DMA boundaries, queue age, priority, overload passed");
  return 0;
}
