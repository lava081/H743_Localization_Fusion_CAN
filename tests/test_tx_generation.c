#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "runtime_tx_generation.h"
static runtime_tx_queue_t q;
static runtime_tx_generation_t g;
static unsigned char loc[133],timed[516],head[81],diag[220];
static void reset(void){runtime_tx_init(&q,0);memset(&g,0,sizeof(g));}
static void offer(unsigned now){assert(runtime_tx_generation_offer(&g,&q,loc,sizeof(loc),timed,sizeof(timed),head,sizeof(head),now,0));}
static void complete(unsigned now){assert(runtime_tx_front(&q,now));runtime_tx_mark_started(&q);runtime_tx_complete(&q,1);}
int main(void){
 reset(); /* Reproduce the old reservation bug: LOC admitted at slot 3, HEAD rejected. */
 assert(runtime_tx_push_tagged(&q,diag,100,0,0,5));assert(runtime_tx_push_tagged(&q,diag,100,0,0,5));
 assert(runtime_tx_push_tagged(&q,loc,133,0,1,WIRE_KIND_LOCALIZATION));
 assert(!runtime_tx_push_tagged(&q,head,81,0,0,WIRE_KIND_HEADING_FUSION));assert(q.full_drops==1);
 reset();assert(runtime_tx_push_tagged(&q,diag,100,0,0,5));assert(runtime_tx_push_tagged(&q,diag,100,0,0,5));
 offer(0);unsigned credit=q.credit_millibytes;assert(!runtime_tx_generation_admit(&g,&q,0));
 assert(q.count==2&&q.credit_millibytes==credit&&q.full_drops==0&&q.accepted==2);
 complete(1);assert(runtime_tx_generation_admit(&g,&q,1));assert(q.count==4);
 assert(q.slots[(q.tail+1)%4].kind==WIRE_KIND_LOCALIZATION);
 assert(q.slots[(q.tail+2)%4].kind==WIRE_KIND_TIMED_STATE);
 assert(q.slots[(q.tail+3)%4].kind==WIRE_KIND_HEADING_FUSION);
 reset();offer(0);assert(!runtime_tx_generation_admit(&g,&q,50));assert(q.count==0&&g.expired_generations==1&&q.stale_drops==3);
 reset();offer(0);assert(runtime_tx_generation_admit(&g,&q,49));assert(!runtime_tx_front(&q,50));assert(q.count==0&&q.stale_drops==3);
 reset(); /* New1Hz diagnostic already in flight cannot be moved or aborted by a probe. */
 assert(runtime_tx_push_tagged(&q,diag,220,0,0,WIRE_KIND_HEADING_DIAG));
 assert(runtime_tx_front(&q,0)->length==220);runtime_tx_mark_started(&q);
 unsigned char heading_inflight[sizeof(runtime_tx_slot_t)];memcpy(heading_inflight,&q.slots[q.tail],sizeof(heading_inflight));
 offer(0);assert(runtime_tx_generation_admit(&g,&q,0));
 runtime_tx_item_t waiting_probe={diag,59,WIRE_KIND_PROBE_REPLY,0};
 assert(!runtime_tx_try_batch(&q,&waiting_probe,1,1,1));assert(!memcmp(heading_inflight,&q.slots[q.tail],sizeof(heading_inflight)));
 runtime_tx_complete(&q,1);assert(runtime_tx_try_batch(&q,&waiting_probe,1,3,1));
 assert(runtime_tx_front(&q,3)->kind==WIRE_KIND_PROBE_REPLY);complete(3);
 assert(runtime_tx_front(&q,4)->kind==WIRE_KIND_LOCALIZATION);complete(4);
 assert(runtime_tx_front(&q,5)->kind==WIRE_KIND_TIMED_STATE);complete(5);
 assert(runtime_tx_front(&q,6)->kind==WIRE_KIND_HEADING_FUSION);complete(6);assert(!q.count);
 reset();offer(0);assert(runtime_tx_generation_admit(&g,&q,0));
 runtime_tx_mark_started(&q);const runtime_tx_slot_t *dma=&q.slots[q.tail];unsigned char snapshot[sizeof(*dma)];memcpy(snapshot,dma,sizeof(*dma));
 runtime_tx_item_t urgent={diag,59,WIRE_KIND_PROBE_REPLY,0};assert(runtime_tx_try_batch(&q,&urgent,1,1,1));assert(!memcmp(snapshot,dma,sizeof(*dma)));
 assert(q.slots[(q.tail+1)%4].kind==WIRE_KIND_PROBE_REPLY);
 runtime_tx_complete(&q,1);complete(100); /* priority completion does not clear active group */
 assert(runtime_tx_front(&q,201)->kind==WIRE_KIND_TIMED_STATE);complete(201);assert(runtime_tx_front(&q,202)->kind==WIRE_KIND_HEADING_FUSION);complete(202);
 reset();offer(0);assert(runtime_tx_generation_admit(&g,&q,0));runtime_tx_mark_started(&q);
 assert(runtime_tx_try_batch(&q,&urgent,1,1,1));runtime_tx_complete(&q,0);
 assert(q.count==1&&q.stale_drops==2&&q.errors==1&&runtime_tx_front(&q,2)->group==0);
 reset();q.credit_millibytes=0;offer(0);for(unsigned i=0;i<9;i++)assert(!runtime_tx_generation_admit(&g,&q,0));assert(q.rate_drops==0&&q.accepted==0);
 assert(runtime_tx_generation_admit(&g,&q,9));
 reset();for(unsigned i=0;i<1000;i++){offer(i);assert(g.pending&&q.count==0);}assert(g.expired_generations==999);assert(!runtime_tx_generation_admit(&g,&q,1049));
 /* Every ring position and IRQ flag arrival timing: flags do not mutate
  * main-owned metadata, urgent insertion cannot move the active IT source. */
 for(unsigned offset=0;offset<4;offset++)for(unsigned failed=0;failed<3;failed++) {
  reset();q.head=q.tail=(uint8_t)offset;offer(UINT32_MAX-20U);
  assert(runtime_tx_generation_admit(&g,&q,UINT32_MAX-20U));
  for(unsigned i=0;i<failed;i++)complete(UINT32_MAX-19U);
  runtime_tx_mark_started(&q);dma=&q.slots[q.tail];memcpy(snapshot,dma,sizeof(*dma));
  assert(runtime_tx_try_batch(&q,&urgent,1,UINT32_MAX-18U,1));
  volatile unsigned irq_done=1;assert(irq_done&&!memcmp(snapshot,dma,sizeof(*dma)));
  runtime_tx_complete(&q,0);assert(q.count==1&&q.slots[q.tail].group==0);
 }
 /* Sustained schema maxima at 20Hz: no rate reduction or hidden attempts.
  * IRQ completion is acknowledged by main, one frame per simulated service. */
 reset();for(unsigned generation=0;generation<200;generation++) {
  unsigned now=generation*50U;offer(now);assert(runtime_tx_generation_admit(&g,&q,now));
  for(unsigned i=0;i<3;i++)complete(now+i+1U);
 }
 assert(q.accepted==600&&q.completed==600&&!q.full_drops&&!q.rate_drops&&!g.expired_generations);
 reset();q.credit_millibytes=0;q.credit_ms=10;
 assert(!runtime_tx_report_ready(&q,100,9)&&q.credit_millibytes==0&&q.credit_ms==10);
 assert(!runtime_tx_report_ready(&q,100,10));
 reset();q.credit_millibytes=0;q.credit_ms=UINT32_MAX-2U;
 assert(runtime_tx_report_ready(&q,1,9)); /* legitimate tick wrap, 12ms credit */
 uint32_t due=50,skipped=0;runtime_report_roll_due(520,&due,50,&skipped);
 assert(due==500&&skipped==9);runtime_report_roll_due(549,&due,50,&skipped);
 assert(due==500&&skipped==9);assert(runtime_due(549,&due,50,&skipped)&&due==550&&skipped==9);
 due=50;skipped=0;runtime_report_roll_due(49,&due,50,&skipped);assert(due==50&&!skipped);
 runtime_report_roll_due(100,&due,50,&skipped);assert(due==100&&skipped==1);
 runtime_report_roll_due(100,&due,50,&skipped);assert(due==100&&skipped==1);
 due=UINT32_MAX-10U;skipped=0;runtime_report_roll_due(89,&due,50,&skipped);assert(due==89&&skipped==2);
 runtime_report_roll_due(90,&due,0,&skipped);assert(due==89&&skipped==2);
 /* HEAD completion releases identity while an unrelated report remains.
  * Wrapped ids must not exempt an unstarted LOC from the 50ms expiry. */
 reset();offer(0);assert(runtime_tx_generation_admit(&g,&q,0));
 complete(1);complete(2);runtime_tx_mark_started(&q);
 runtime_tx_item_t independent={diag,59,5,0};assert(runtime_tx_try_batch(&q,&independent,1,3,0));
 runtime_tx_complete(&q,1);assert(q.count==1&&q.active_group==0);
 g.next_group=255;offer(4);assert(runtime_tx_generation_admit(&g,&q,4));
 complete(5);assert(!runtime_tx_front(&q,54)&&q.count==0&&q.stale_drops==3);
 /* Probe metadata has stable m2/id/nonce; only queue-head samples m3. */
 reset();runtime_probe_pending_t p={0};wire_v3_header_t h={.kind=WIRE_KIND_PROBE_REPLY,.attempt_sequence=123};memset(h.boot_id,0x42,16);
 wire_payload_probe_reply_t reply={.m2_tick_us=1000};memset(reply.echo_nonce,0x31,16);
 assert(runtime_probe_offer(&p,&q,&h,&reply,1));assert(runtime_probe_admit(&p,&q,2));uint32_t id;uint64_t m2;
 assert(runtime_probe_encode_head(&q.slots[q.tail],5000,&id,&m2));assert(id==123&&m2==1000&&q.slots[q.tail].length<=59);
 unsigned char raw[WIRE_V3_RAW_CAPACITY];wire_v3_frame_t f;assert(wire_v3_decode(q.slots[q.tail].data,q.slots[q.tail].length-1,raw,sizeof(raw),&f));
 wire_payload_probe_reply_t decoded;assert(wire_schema_decode_probe_reply(f.payload,f.payload_length,&decoded));assert(decoded.m3_delta_us==4000&&decoded.m2_tick_us==1000&&!memcmp(decoded.echo_nonce,reply.echo_nonce,16));
 puts("atomic/full/urgent/in-flight/age/overload/failure/probe metadata regressions passed");return 0;
}
