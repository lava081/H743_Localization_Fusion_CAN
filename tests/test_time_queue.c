#include "runtime_budget.h"
#include "mcu_time_ref.h"
#include "wire_session.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
  uint8_t data[128]={0},nonce[16]={1};runtime_tx_queue_t q;
  runtime_report_tracker_t tracker={0};mcu_time_ref_t clock;
  wire_session_t session;wire_session_init(&session,nonce,1);
  mcu_time_ref_init(&clock,1);
  mcu_time_ref_support_t proof={.counter_epoch=1,.source_epoch=1,.config_epoch=1,
    .expires_tick_us=10000000,.tai_minus_utc_s=37,.qualified=1,.leap_state=0};
  mcu_time_ref_support(&clock,0,&proof);
  assert(!mcu_time_ref_pps(&clock,0,0,0));
  assert(!mcu_time_ref_pps(&clock,1000000,1,0));
  assert(mcu_time_ref_coarse_seed(&clock,1600000,1500000,
    INT64_C(1800000000500000000),0,1,1,1));
  assert(mcu_time_ref_pps(&clock,2000000,2,0));
  assert(clock.tai_valid && clock.utc_valid);
  runtime_report_attempt(&tracker,0,clock.map_sequence,1);
  runtime_tx_init(&q,0);
  runtime_tx_watch_report(&q,WIRE_KIND_CLOCK_REF,&tracker);
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),0,0,WIRE_KIND_HELLO));
  runtime_tx_mark_started(&q); /* An actual in-flight slot cannot be moved. */
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),0,0,WIRE_KIND_WHEEL));
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),0,0,WIRE_KIND_NAV_DIAG));
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),0,1,WIRE_KIND_LOCALIZATION));
  mcu_time_ref_invalidate(&clock,MCU_TIME_REASON_NO_LABEL);
  uint64_t invalid_sequence=clock.map_sequence;
  assert(!clock.tai_valid && !clock.utc_valid); /* Independent of TX queue. */
  assert(runtime_report_due(&tracker,100,invalid_sequence));
  int accepted=runtime_tx_push_tagged(&q,data,sizeof(data),100,0,WIRE_KIND_CLOCK_REF);
  assert(!accepted && q.full_drops==1);
  runtime_report_attempt(&tracker,100,invalid_sequence,accepted);
  assert(tracker.accepted_sequence!=invalid_sequence);
  assert(!runtime_report_due(&tracker,199,invalid_sequence));
  assert(!runtime_tx_push_urgent_tagged(&q,data,sizeof(data),100,WIRE_KIND_PROBE_REPLY));
  assert(q.full_drops==2 && q.slots[q.tail].kind==WIRE_KIND_HELLO);
  runtime_tx_complete(&q,1);runtime_tx_complete(&q,1);
  assert(runtime_report_due(&tracker,200,invalid_sequence));
  accepted=runtime_tx_push_tagged(&q,data,sizeof(data),200,0,WIRE_KIND_CLOCK_REF);
  assert(accepted);runtime_report_attempt(&tracker,200,invalid_sequence,accepted);
  assert(tracker.accepted_sequence==invalid_sequence);
  assert(!runtime_report_due(&tracker,1199,invalid_sequence));
  assert(runtime_report_due(&tracker,1200,invalid_sequence));
  assert(session.barrier_pending); /* Enqueue is not physical completion. */
  wire_session_tx_completed(&session,WIRE_KIND_CLOCK_REF);assert(session.barrier_pending);
  wire_session_tx_completed(&session,WIRE_KIND_HELLO);assert(session.barrier_pending);
  wire_session_tx_completed(&session,WIRE_KIND_CLOCK_REF);assert(!session.barrier_pending);
  assert(!runtime_tx_front(&q,351));assert(q.stale_drops==3 && !q.count);
  assert(!tracker.accepted && runtime_report_due(&tracker,351,invalid_sequence));
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),400,0,WIRE_KIND_CLOCK_REF));
  runtime_report_attempt(&tracker,400,invalid_sequence,1);
  runtime_tx_mark_started(&q);runtime_tx_complete(&q,0);
  assert(q.errors==1 && !tracker.accepted);
  assert(!runtime_report_due(&tracker,499,invalid_sequence));
  assert(runtime_report_due(&tracker,500,invalid_sequence));
  /* Counter/session rotation purges pending slots but preserves in-flight. */
  runtime_tx_init(&q,0);
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),0,1,WIRE_KIND_LOCALIZATION));
  runtime_tx_mark_started(&q);
  assert(runtime_tx_push_tagged(&q,data,sizeof(data),0,0,WIRE_KIND_PROBE_REPLY));
  runtime_tx_purge_pending(&q);assert(q.count==1 && q.stale_drops==1);
  assert(wire_session_rotate_counter(&session,2) && session.barrier_pending);
  puts("time queue: full2, expiry3, tx_error1, enqueue-loss retry, immediate clock revoke and physical session barrier passed");
  return 0;
}
