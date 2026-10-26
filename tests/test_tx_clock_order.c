#include "runtime_tx_generation.h"
#include "telemetry_v3.h"
#include "wire_session.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t raw[WIRE_V3_RAW_CAPACITY];static wire_v3_frame_t frame;
static size_t decode(const uint8_t *bytes,size_t n)
{size_t end=0;while(end<n&&bytes[end])end++;assert(end<n&&wire_v3_decode(bytes,end,raw,sizeof(raw),&frame));return end+1;}
static mcu_time_ref_t live={.counter_epoch=1,.reference_epoch=1,.mapping_epoch=1,
 .source_epoch=1,.map_sequence=1,.anchor_tick_us=1000000,.anchor_tai_ns=10000000000LL,
 .period_us=1000013,.support_expires_tick_us=2500000,.tai_valid=1,.utc_valid=1,
 .integer_contract_verified=1,.tai_minus_utc_s=37,.state=MCU_TIME_LOCKED};
static wire_session_t session;static telemetry_v3_clock_snapshot_t snapshot;
static runtime_tx_queue_t q;static runtime_tx_generation_t g;
static imu_sample_t imu;
static gnss_sample_t gnss[2];
static zed_f9p_stats_t stats[2];
static wheel_sample_t wheels;
const imu_sample_t *yb_mra02_latest(void){return &imu;}
const gnss_sample_t *zed_f9p_latest(f9p_id_t id){return &gnss[id];}
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id){return &stats[id];}
const wheel_sample_t *chassis_can_latest(void){return &wheels;}
bool zed_f9p_heading_is_fresh(f9p_id_t id,uint32_t now){(void)id;(void)now;return false;}
static void evaluation(fusion_timing_snapshot_t *t,uint64_t tick)
{
 *t=(fusion_timing_snapshot_t){.counter_epoch=live.counter_epoch,.reference_epoch=live.reference_epoch,
  .mapping_epoch=live.mapping_epoch,.map_sequence=live.map_sequence,.evaluation_tick_us=tick,
  .evaluation_time_valid=1,.tai_valid=live.tai_valid,.utc_valid=live.utc_valid,.tai_ns=10000000000LL};
 telemetry_v3_clock_capture(&snapshot,&live,tick);
}
static size_t prefix(fusion_timing_snapshot_t *t,uint8_t *bytes,size_t cap,uint64_t now)
{wire_v3_header_t h=wire_session_header(&session,WIRE_KIND_CLOCK_REF,now);return telemetry_v3_clock_prefix(&snapshot,&live,t,&h,bytes,cap);}
static uint64_t cold_tick;
static void cold_clock(fusion_timing_snapshot_t *t){evaluation(t,cold_tick);}
static void cold_start(void)
{
 mcu_time_ref_t saved=live;live=(mcu_time_ref_t){.counter_epoch=1};
 fusion_pipeline_init();fusion_pipeline_set_time_interfaces(cold_clock,0);
 for(unsigned now=10;now<=50;now+=10){cold_tick=now*1000ULL;fusion_pipeline_step_100hz(now);}
 FusionPose_t pose;assert(Fusion_GetPose(&pose));
 assert(!pose.position_valid&&!pose.heading_valid&&!pose.timing.tai_valid&&pose.timing.pose_sequence==5);
 uint8_t bytes[RUNTIME_CLOCK_REF_WIRE_BYTES];
 size_t n=prefix(&pose.timing,bytes,sizeof(bytes),50001);assert(n);
 decode(bytes,n);wire_payload_clock_ref_t ref;assert(wire_schema_decode_clock_ref(frame.payload,frame.payload_length,&ref));
 assert(!ref.tai_valid&&!ref.utc_valid&&ref.qualification==WIRE_ENUM_TIME_QUALITY_UNKNOWN);
 assert(session.barrier_pending);
 wire_session_tx_completed(&session,WIRE_KIND_CLOCK_REF);assert(!session.barrier_pending);
 wire_v3_frame_t request={0};request.header.kind=WIRE_KIND_PROBE_REQ;request.header.boot_id[0]=9;
 wire_payload_probe_reply_t reply;assert(wire_session_probe(&session,&request,100,100000,&reply));
 live=saved;puts("cold NO_SENSORS evaluation publishes unqualified reference and opens probe/seed barrier");
}
static void mismatch_cases(void)
{
 fusion_timing_snapshot_t t;uint8_t bytes[RUNTIME_CLOCK_REF_WIRE_BYTES];
 for(unsigned bad=0;bad<10;bad++) {
  evaluation(&t,1000000);mcu_time_ref_t saved=live;
  if(bad==0)t.evaluation_tick_us++;
  if(bad==1)t.counter_epoch++;
  if(bad==2)t.reference_epoch++;
  if(bad==3)t.mapping_epoch++;
  if(bad==4)t.map_sequence++;
  if(bad==5)live.source_epoch++;
  if(bad==6)live.reference_epoch++;
  if(bad==7)live.tai_valid=0;
  if(bad==8)live.utc_valid=0;
  if(bad==9)snapshot.captured=0;
  assert(!prefix(&t,bytes,sizeof(bytes),1100000));assert(!t.tai_valid&&!t.utc_valid&&!t.tai_ns);live=saved;
 }
 evaluation(&t,1000000);assert(!prefix(&t,bytes,1,1100000)&&!t.tai_valid&&!t.utc_valid);
}
/* Main-loop phases: live changes may fall between100Hz evaluation and20Hz
 * reports. Use frozen exact map; never revive a revoked source/reference. */
static void phases_and_wire(void)
{
 snapshot=(telemetry_v3_clock_snapshot_t){0};
 fusion_timing_snapshot_t t={0};uint64_t last_sequence=0;uint32_t last_epoch=0;
 unsigned qualified=0,degraded=0,refs=0,poses=0;size_t maximum_prefix=0,maximum_first=0,total=0;
 for(unsigned now=0;now<1000;now++) {
  if(now%7==0)live.map_sequence++;
  if(now==200){live.source_epoch++;live.reference_epoch++;live.tai_valid=live.utc_valid=0;}
  if(now==400){live.reference_epoch++;live.tai_valid=live.utc_valid=1;}
  if(now%10==3)evaluation(&t,1000000+now*1000ULL);
  if(now%50||!snapshot.captured)continue;
  fusion_timing_snapshot_t sent=t;
  uint8_t first[RUNTIME_REF_LOC_WIRE_BYTES],timed[RUNTIME_TIMED_WIRE_BYTES],head[RUNTIME_HEAD_WIRE_BYTES];
  size_t nr=prefix(&sent,first,RUNTIME_CLOCK_REF_WIRE_BYTES,1000000+now*1000ULL);
  if(now==200||now==400){assert(!nr&&!sent.tai_valid&&!sent.utc_valid);degraded++;}else { if(!nr)fprintf(stderr,"prefix failed now=%u tai=%u ref=%u map=%llu snapshot=%llu eval=%llu frozen=%llu\n",now,live.tai_valid,live.reference_epoch,(unsigned long long)live.map_sequence,(unsigned long long)snapshot.reference.map_sequence,(unsigned long long)sent.evaluation_tick_us,(unsigned long long)snapshot.evaluation_tick_us);assert(nr); }
  if(nr) {
   assert(decode(first,nr)==nr&&frame.header.kind==WIRE_KIND_CLOCK_REF);
   wire_payload_clock_ref_t r;assert(wire_schema_decode_clock_ref(frame.payload,frame.payload_length,&r));
   assert(r.map_sequence==sent.map_sequence&&r.map_sequence<=live.map_sequence);
   assert(r.reference_epoch==sent.reference_epoch&&r.source_epoch==live.source_epoch);
   assert(r.map_sequence>=last_sequence&&r.reference_epoch>=last_epoch);
   last_sequence=r.map_sequence;last_epoch=r.reference_epoch;refs++;
  }
  FusionPose_t pose={0};wire_payload_localization_t l;telemetry_v3_localization(&l,&pose,0,0,0);
  uint8_t payload[WIRE_PAYLOAD_TIMED_STATE_BYTES];size_t n=wire_schema_encode_localization(payload,sizeof(payload),&l);assert(n);
  wire_v3_header_t lh=wire_session_header(&session,WIRE_KIND_LOCALIZATION,1000000+now*1000ULL);
  size_t nl=wire_v3_encode(first+nr,sizeof(first)-nr,&lh,payload,n);assert(nl);
  wire_payload_timed_state_t ts={.counter_epoch=sent.counter_epoch,.reference_epoch=sent.reference_epoch,
   .mapping_epoch=sent.mapping_epoch,.map_sequence=sent.map_sequence,.evaluation_tick_us=sent.evaluation_tick_us,
   .tai_valid=sent.tai_valid,.utc_valid=sent.utc_valid,.tai_ns=sent.tai_ns};
  n=wire_schema_encode_timed_state(payload,sizeof(payload),&ts);assert(n);
  wire_v3_header_t th=wire_session_header(&session,WIRE_KIND_TIMED_STATE,1000000+now*1000ULL);
  size_t nt=wire_v3_encode(timed,sizeof(timed),&th,payload,n);assert(nt);
  wire_payload_heading_fusion_t h={0};n=wire_schema_encode_heading_fusion(payload,sizeof(payload),&h);assert(n);
  wire_v3_header_t hh=wire_session_header(&session,WIRE_KIND_HEADING_FUSION,1000000+now*1000ULL);
  size_t nh=wire_v3_encode(head,sizeof(head),&hh,payload,n);assert(nh);
  assert(runtime_tx_generation_offer(&g,&q,first,nr+nl,timed,nt,head,nh,now,nr?WIRE_KIND_CLOCK_REF:0));
  assert(runtime_tx_generation_admit(&g,&q,now));
  const runtime_tx_slot_t *slot=runtime_tx_front(&q,now);assert(slot&&slot->prefix_kind==(nr?WIRE_KIND_CLOCK_REF:0));
  size_t off=0;if(nr)off=decode(slot->data,slot->length);
  assert(decode(slot->data+off,slot->length-off)==nl&&frame.header.kind==WIRE_KIND_LOCALIZATION);
  assert(off+nl==slot->length);poses++;
  runtime_tx_mark_started(&q);uint8_t saved[RUNTIME_REF_LOC_WIRE_BYTES];memcpy(saved,slot->data,slot->length);
  runtime_tx_item_t urgent={head,59,WIRE_KIND_PROBE_REPLY,0};assert(runtime_tx_try_batch(&q,&urgent,1,now,1));
  assert(!memcmp(saved,slot->data,slot->length));
  if(slot->prefix_kind)wire_session_tx_completed(&session,slot->prefix_kind);
  wire_session_tx_completed(&session,slot->kind);runtime_tx_complete(&q,1);
  assert(runtime_tx_front(&q,now)->kind==WIRE_KIND_PROBE_REPLY);runtime_tx_complete(&q,1);
  slot=runtime_tx_front(&q,now);assert(slot->kind==WIRE_KIND_TIMED_STATE);decode(slot->data,slot->length);
  wire_payload_timed_state_t check;assert(wire_schema_decode_timed_state(frame.payload,frame.payload_length,&check));
  assert(check.map_sequence==ts.map_sequence&&check.tai_valid==ts.tai_valid&&check.tai_ns==ts.tai_ns);
  qualified+=check.tai_valid;runtime_tx_complete(&q,1);runtime_tx_complete(&q,1);
  if(nr>maximum_prefix)maximum_prefix=nr;
  if(nr+nl>maximum_first)maximum_first=nr+nl;
  total+=nr+nl+nt+nh;
 }
 assert(poses==19&&refs==17&&degraded==2&&qualified&&!q.count&&!session.barrier_pending);
 printf("productionPB max_prefix=%zu max_ref_loc=%zu aggregate19generations=%zu qualified=%u degraded=%u\n",maximum_prefix,maximum_first,total,qualified,degraded);
}
static void maxima_and_failures(void)
{
 uint8_t joined[RUNTIME_REF_LOC_WIRE_BYTES]={0},timed[RUNTIME_TIMED_WIRE_BYTES]={0},head[RUNTIME_HEAD_WIRE_BYTES]={0};
 for(unsigned offset=0;offset<4;offset++)for(unsigned fail=0;fail<3;fail++) {
  runtime_tx_init(&q,0);memset(&g,0,sizeof(g));q.head=q.tail=(uint8_t)offset;
  assert(runtime_tx_generation_offer(&g,&q,joined,sizeof(joined),timed,sizeof(timed),head,sizeof(head),0,WIRE_KIND_CLOCK_REF));
  assert(runtime_tx_generation_admit(&g,&q,0));for(unsigned i=0;i<fail;i++)runtime_tx_complete(&q,1);
  runtime_tx_mark_started(&q);runtime_tx_item_t probe={head,59,WIRE_KIND_PROBE_REPLY,0};assert(runtime_tx_try_batch(&q,&probe,1,0,1));
  runtime_tx_complete(&q,0);assert(q.count==1&&q.slots[q.tail].kind==WIRE_KIND_PROBE_REPLY&&!q.slots[q.tail].prefix_kind);
 }
 runtime_tx_init(&q,0);memset(&g,0,sizeof(g));q.credit_millibytes=0;
 assert(runtime_tx_generation_offer(&g,&q,joined,sizeof(joined),timed,sizeof(timed),head,sizeof(head),0,WIRE_KIND_CLOCK_REF));
 assert(!runtime_tx_generation_admit(&g,&q,10));assert(g.pending&&!q.count&&!q.rate_drops&&!q.full_drops);
 assert(runtime_tx_generation_admit(&g,&q,11));assert(q.count==3&&q.slots[q.tail].prefix_kind==WIRE_KIND_CLOCK_REF);
 assert(!runtime_tx_front(&q,50)&&!q.count&&q.stale_drops==3);
 assert(runtime_tx_generation_offer(&g,&q,joined,133,timed,sizeof(timed),head,sizeof(head),100,0));
 assert(runtime_tx_generation_admit(&g,&q,100)&&!q.slots[q.tail].prefix_kind);
}
int main(void)
{
 uint8_t boot[16]={1};wire_session_init(&session,boot,1);wire_session_tx_completed(&session,WIRE_KIND_HELLO);
 runtime_tx_init(&q,0);cold_start();mismatch_cases();phases_and_wire();maxima_and_failures();
 puts("exact frozen map/order/revocation/qualification/urgent/credit/failure regressions passed");return 0;
}
