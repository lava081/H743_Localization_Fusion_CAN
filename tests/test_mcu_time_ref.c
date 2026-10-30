#include "mcu_time_ref.h"
#include "wire_schema_generated.h"
#include "telemetry_v3.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#define NS INT64_C(1000000000)
#define UTC INT64_C(1800000000000000000)
#define TAI (UTC+37*NS)
static unsigned cases;
static wire_payload_clock_ref_t projected_reference(const mcu_time_ref_t *s)
{
  /* Exercise the same production projection main calls, then its PB codec. */
  wire_payload_clock_ref_t out,p;telemetry_v3_clock_ref(&p,s);
  uint8_t bytes[WIRE_PAYLOAD_CLOCK_REF_BYTES];
  size_t n=wire_schema_encode_clock_ref(bytes,sizeof(bytes),&p);
  assert(n && wire_schema_decode_clock_ref(bytes,n,&out));return out;
}
static mcu_time_ref_support_t proof(uint64_t until)
{
  mcu_time_ref_support_t p={.counter_epoch=7,.source_epoch=11,.config_epoch=22,
    .expires_tick_us=until,.tai_minus_utc_s=37,.qualified=1,.leap_state=0};
  return p;
}
static void begin(mcu_time_ref_t *s)
{
  mcu_time_ref_init(s,7);mcu_time_ref_support_t p=proof(UINT64_C(100000000));
  mcu_time_ref_support(s,0,&p);
  assert(!s->integer_contract_verified && !s->tai_valid);
  assert(!mcu_time_ref_pps(s,0,0,0));assert(!mcu_time_ref_pps(s,1000000,1,0));
}
static int seed(mcu_time_ref_t *s,uint64_t now,uint64_t m2)
{return mcu_time_ref_coarse_seed(s,now,m2,UTC+490000000,20000000,7,11,22);}
static void lock(mcu_time_ref_t *s)
{
  begin(s);assert(seed(s,1600000,1500000));
  assert(s->pending && !s->integer_contract_verified);
  uint32_t ref=s->reference_epoch,mapping=s->mapping_epoch;
  assert(mcu_time_ref_pps(s,2000000,2,0));
  assert(s->reference_epoch>ref && s->mapping_epoch>mapping);
  assert(s->tai_valid && s->utc_valid && s->integer_contract_verified);
  assert(s->anchor_tai_ns==TAI+NS && s->anchor_tick_us==2000000);
}
static void revoked(const mcu_time_ref_t *s)
{
  assert(!s->tai_valid && !s->utc_valid && !s->integer_contract_verified);
  assert(!s->pending && !s->anchors_used);
  assert(!s->uncertainty_known && !s->rate_bound_known);
}
static void startup_and_absolute_arithmetic(void)
{
  int64_t tai=0;mcu_time_ref_t s;mcu_time_ref_init(&s,7);
  mcu_time_ref_expire(&s,5000000);assert(s.state==MCU_TIME_UNSYNCED && !s.pps_seen);
  assert(!seed(&s,1600000,1500000));assert(!s.pending);
  assert(mcu_time_ref_gps_tai(2441,432000000,123,&tai));
  assert(tai==(INT64_C(315964800)+INT64_C(2441)*604800+432000+19)*NS+123);
  assert(!mcu_time_ref_gps_tai(-1,0,0,&tai));
  assert(!mcu_time_ref_gps_tai(2441,604800000,0,&tai));
  assert(!mcu_time_ref_gps_tai(2441,0,INT32_MAX,&tai));
  assert(mcu_time_ref_gps_tai(14000,604799999,999999999,&tai));
  assert(!mcu_time_ref_gps_tai(14001,0,0,&tai));
  assert(!mcu_time_ref_gps_tai(2441,0,0,0));
  cases++;
}
static void ordinary_seed_and_continuation(void)
{
  mcu_time_ref_t s;lock(&s);
  int64_t tai;uint64_t tick;
  assert(mcu_time_ref_evaluate(&s,2500000,&tai) && tai==TAI+NS+NS/2);
  assert(mcu_time_ref_inverse(&s,TAI+NS+NS/2,&tick) && tick==2500000);
  assert(mcu_time_ref_inverse(&s,TAI+NS/2,&tick) && tick==1500000);
  assert(!mcu_time_ref_evaluate(&s,1999999,&tai));
  assert(!mcu_time_ref_evaluate(&s,3500001,&tai));
  assert(!mcu_time_ref_inverse(&s,INT64_MIN,&tick));
  assert(!mcu_time_ref_inverse(&s,INT64_MAX,&tick));
  for(unsigned i=3;i<80;++i)assert(mcu_time_ref_pps(&s,(uint64_t)i*1000000,i,0));
  assert(s.anchor_tai_ns==TAI+78*NS && s.anchors_used==MCU_TIME_ANCHORS);
  assert(!s.uncertainty_known && !s.rate_bound_known && s.timtp_sequence==0);
  assert(!seed(&s,79500000,79500000)); /* No re-anchor while already qualified. */
  cases++;
}
static void seed_after_following_edge(void)
{
  mcu_time_ref_t s;begin(&s);assert(!mcu_time_ref_pps(&s,2000000,2,0));
  assert(seed(&s,2100000,1500000));assert(s.tai_valid && !s.pending);
  assert(s.anchor_tai_ns==TAI+NS && s.period_us==1000000);
  cases++;
}
static void same_second_closed_interval(void)
{
  mcu_time_ref_t s;
  struct bounds {int64_t lower;uint64_t width;int ok;} b[]={
    {UTC,0,1},{UTC,999999999,1},{UTC+999999999,0,1},
    {UTC,1000000000,0},{UTC+999999999,1,0},{0,0,0},
    {-1,0,0},{INT64_MAX,1,0},{INT64_MAX-10,11,0},
    {INT64_MAX-100,0,0},{UTC,UINT64_MAX,0}};
  for(unsigned i=0;i<sizeof(b)/sizeof(b[0]);++i) {
    begin(&s);assert(!mcu_time_ref_pps(&s,2000000,2,0));
    assert(mcu_time_ref_coarse_seed(&s,2100000,1500000,b[i].lower,b[i].width,7,11,22)==b[i].ok);
    assert((s.tai_valid!=0)==(b[i].ok!=0));
  }
  cases++;
}
static void middle_quarter_guard(void)
{
  const uint64_t m2s[]={1000000,1249999,1250000,1500000,1750000,1750001,2000000};
  for(unsigned i=0;i<sizeof(m2s)/sizeof(m2s[0]);++i) {
    mcu_time_ref_t s;begin(&s);assert(!mcu_time_ref_pps(&s,2000000,2,0));
    int ok=i>=2 && i<=4;assert(seed(&s,2100000,m2s[i])==ok);
    assert((s.tai_valid!=0)==ok);
  }
  /* Non-nominal period uses measured quarters, including exact boundaries. */
  for(unsigned i=0;i<3;++i) {
    mcu_time_ref_t s;begin(&s);assert(!mcu_time_ref_pps(&s,2100000,2,0));
    uint64_t m2=1274999U+i;
    assert(seed(&s,2200000,m2)==(i!=0));
  }
  cases++;
}
static void period_and_capture_faults(void)
{
  const uint64_t periods[]={899999,900000,1000000,1100000,1100001};
  for(unsigned i=0;i<5;++i)for(unsigned prior=0;prior<2;++prior) {
    mcu_time_ref_t s;mcu_time_ref_init(&s,7);mcu_time_ref_support_t p=proof(10000000);
    mcu_time_ref_support(&s,0,&p);assert(!mcu_time_ref_pps(&s,0,0,0));
    uint64_t prev=prior?periods[i]:1000000,next=prev+(prior?1000000:periods[i]);
    assert(!mcu_time_ref_pps(&s,prev,1,0));assert(!mcu_time_ref_pps(&s,next,2,0));
    int ok=i>=1 && i<=3;
    assert(seed(&s,next+100000,prev+(next-prev)/2)==ok);
  }
  for(unsigned fault=0;fault<4;++fault) {
    mcu_time_ref_t s;lock(&s);uint32_t ref=s.reference_epoch;
    if(fault==0)assert(!mcu_time_ref_pps(&s,3000000,3,1));
    if(fault==1)assert(!mcu_time_ref_pps(&s,3000000,4,0));
    if(fault==2)assert(!mcu_time_ref_pps(&s,2000000,2,0));
    if(fault==3)assert(!mcu_time_ref_pps(&s,2899999,3,0));
    revoked(&s);assert(s.reference_epoch>ref);
  }
  /* A dirty edge cannot be one endpoint of a new accepted pair. */
  mcu_time_ref_t s;begin(&s);assert(!mcu_time_ref_pps(&s,2000000,2,1));
  assert(!mcu_time_ref_pps(&s,3000000,3,0));
  assert(!mcu_time_ref_pps(&s,4000000,4,0));assert(!seed(&s,4100000,3500000));
  assert(!mcu_time_ref_pps(&s,5000000,5,0));
  assert(seed(&s,5100000,4500000));assert(s.tai_valid);
  cases++;
}
static void seed_replay_and_ttl(void)
{
  mcu_time_ref_t s;begin(&s);assert(seed(&s,1600000,1500000));
  uint64_t m2=s.pending_received_us,high=s.seed_highwater_us,map=s.map_sequence;
  assert(!seed(&s,1700000,1500000));assert(!seed(&s,1700000,1600000));
  assert(s.pending_received_us==m2 && s.seed_highwater_us==high && s.map_sequence==map);
  assert(mcu_time_ref_pps(&s,2000000,2,0));assert(!seed(&s,2100000,1500000));
  mcu_time_ref_invalidate(&s,MCU_TIME_REASON_NO_LABEL);revoked(&s);
  assert(!seed(&s,2200000,1500000)); /* Revocation cannot resurrect spent seed. */
  begin(&s);assert(!mcu_time_ref_pps(&s,2000000,2,0));
  assert(seed(&s,3000000,1500000)); /* Closed 1.5 s TTL. */
  begin(&s);assert(!mcu_time_ref_pps(&s,2000000,2,0));
  assert(!seed(&s,3000001,1500000));
  begin(&s);assert(!seed(&s,1499999,1500000));
  begin(&s);assert(seed(&s,1600000,1500000));
  mcu_time_ref_expire(&s,3000001);revoked(&s);
  assert(!seed(&s,3000002,1500000));
  cases++;
}
static void support_and_epoch_gates(void)
{
  for(unsigned fault=0;fault<8;++fault) {
    mcu_time_ref_t s;lock(&s);mcu_time_ref_support_t p=proof(10000000);
    if(fault==0)p.qualified=0;
    if(fault==1)p.source_epoch++;
    if(fault==2)p.config_epoch++;
    if(fault==3)p.counter_epoch++;
    if(fault==4)p.tai_minus_utc_s++;
    if(fault==5)p.leap_state=1;
    if(fault==6)p.expires_tick_us=2100000;
    if(fault==7)p.tai_minus_utc_s=129;
    uint32_t ref=s.reference_epoch;mcu_time_ref_support(&s,2100000,&p);
    revoked(&s);assert(s.reference_epoch>ref);
  }
  mcu_time_ref_t s;lock(&s);mcu_time_ref_support_t p=proof(10000000);
  uint32_t ref=s.reference_epoch;uint64_t map=s.map_sequence;
  mcu_time_ref_support(&s,2100000,&p);assert(s.tai_valid && s.reference_epoch==ref && s.map_sequence==map);
  mcu_time_ref_support(&s,2200000,0);revoked(&s);
  /* Even a refreshed identical proof cannot bridge an unobserved expiry gap. */
  begin(&s);p=proof(2100000);mcu_time_ref_support(&s,1100000,&p);
  assert(seed(&s,1600000,1500000));assert(mcu_time_ref_pps(&s,2000000,2,0));
  p.expires_tick_us=10000000;mcu_time_ref_support(&s,2100000,&p);revoked(&s);
  /* Every seed epoch must match support, independently of the ledger. */
  for(unsigned i=0;i<3;++i) {
    begin(&s);assert(!mcu_time_ref_coarse_seed(&s,1600000,1500000,UTC,0,
      i==0?8:7,i==1?12:11,i==2?23:22));assert(!s.pending);
  }
  /* Recovered lock proof cannot retroactively qualify pulses captured while
   * that proof was absent. Require a fresh, independently qualified triplet. */
  begin(&s);p=proof(10000000);p.qualified=0;mcu_time_ref_support(&s,1100000,&p);
  assert(!mcu_time_ref_pps(&s,2000000,2,0));
  assert(!mcu_time_ref_pps(&s,3000000,3,0));
  p.qualified=1;mcu_time_ref_support(&s,3100000,&p);
  assert(!s.captures_used && seed(&s,3200000,2500000));
  assert(s.pending && !s.tai_valid);
  assert(!mcu_time_ref_pps(&s,4000000,4,0));
  assert(!mcu_time_ref_pps(&s,5000000,5,0));
  assert(seed(&s,5600000,5500000));assert(mcu_time_ref_pps(&s,6000000,6,0));
  cases++;
}
static void freshness_and_expiry(void)
{
  mcu_time_ref_t s;lock(&s);uint32_t ref=s.reference_epoch;
  mcu_time_ref_expire(&s,3500000);assert(s.tai_valid);
  mcu_time_ref_expire(&s,3500001);revoked(&s);
  assert(s.state==MCU_TIME_HOLDOVER && s.reference_epoch>ref);
  uint64_t map=s.map_sequence;mcu_time_ref_expire(&s,4000000);assert(s.map_sequence==map);
  lock(&s);mcu_time_ref_support_t p=proof(2300000);mcu_time_ref_support(&s,2100000,&p);
  int64_t tai;uint64_t tick;
  assert(mcu_time_ref_evaluate(&s,2299999,&tai));
  assert(!mcu_time_ref_evaluate(&s,2300000,&tai));
  assert(!mcu_time_ref_inverse(&s,TAI+NS+300000000,&tick));
  mcu_time_ref_expire(&s,2300000);revoked(&s);
  lock(&s);mcu_time_ref_expire(&s,1999999);revoked(&s);
  cases++;
}
static void absolute_labels_and_nonrenewal(void)
{
  mcu_time_ref_t s;begin(&s);
  assert(!mcu_time_ref_label_next(&s,1100000,TAI,11,1,1,37,1,0,42,1));
  assert(!s.tai_valid && !s.pending);assert(seed(&s,1600000,1500000));
  assert(mcu_time_ref_pps(&s,2000000,2,0));
  uint64_t map=s.map_sequence,deadline=s.support_expires_tick_us;
  assert(!mcu_time_ref_label_next(&s,2100000,TAI,11,1,1,37,1,0,42,1));
  assert(!mcu_time_ref_label_next(&s,2100001,TAI-100*NS,11,2,2,37,1,0,42,1));
  assert(s.map_sequence==map && !s.timtp_sequence && s.support_expires_tick_us==deadline);
  assert(mcu_time_ref_label_next(&s,2100002,TAI+NS,11,3,3,37,0,0,42,1));
  assert(s.tai_valid && s.utc_valid && s.raw_qerr_ps==42 && s.qerr_valid);
  assert(!mcu_time_ref_label_next(&s,2200000,TAI+NS,11,3,3,37,1,0,0,1));
  assert(mcu_time_ref_label_next(&s,2200001,TAI+2*NS,11,4,4,37,1,0,0,0));
  assert(s.anchor_tai_ns==TAI+NS && !s.qerr_valid && !s.pending);
  assert(mcu_time_ref_pps(&s,3000000,3,0));assert(s.anchor_tai_ns==TAI+2*NS);
  /* TP event predating a later PVT/capture is not a counter reset. */
  assert(mcu_time_ref_label_next(&s,2500000,TAI+2*NS,11,5,5,37,1,0,0,1));
  assert(!mcu_time_ref_label_next(&s,3100000,TAI+4*NS,11,6,6,37,1,0,0,1));revoked(&s);
  for(unsigned i=0;i<3;++i) {
    lock(&s);assert(!mcu_time_ref_label_next(&s,2100000,TAI+NS,i==0?12:11,1,1,
      i==1?38:37,1,i==2?1:0,0,0));revoked(&s);
  }
  cases++;
}
static void unqualified_labels_preserve_acquisition(void)
{
  mcu_time_ref_t s;mcu_time_ref_init(&s,7);
  /* Live failure: source is known but no complete UTC cohort exists yet.
   * Its unset offset is zero; valid TIM-TP labels carry TAI-UTC=37. Those
   * unusable labels must not repeatedly revoke every collected PPS triplet. */
  mcu_time_ref_support_t p=proof(10000000);p.qualified=0;p.tai_minus_utc_s=0;
  mcu_time_ref_support(&s,0,&p);
  for(unsigned pulse=0;pulse<5;++pulse) {
    assert(!mcu_time_ref_pps(&s,(uint64_t)pulse*1000000,pulse,0));
    uint32_t reference=s.reference_epoch,mapping=s.mapping_epoch;
    uint64_t revision=s.map_sequence,deadline=s.support_expires_tick_us;
    uint8_t captures=s.captures_used;
    assert(!mcu_time_ref_label_next(&s,(uint64_t)pulse*1000000+100000,
      TAI+(int64_t)(pulse+1)*NS,11,pulse+1,pulse+1,37,1,0,42,1));
    assert(s.reference_epoch==reference && s.mapping_epoch==mapping && s.map_sequence==revision);
    assert(s.captures_used==captures && s.support_expires_tick_us==deadline);
    assert(s.state==MCU_TIME_ACQUIRING && !s.tai_valid && !s.utc_valid && !s.pending);
    assert(!s.integer_contract_verified && !s.qerr_valid && !s.uncertainty_known && !s.rate_bound_known);
  }
  /* Even with qualified support, a label cannot precede the actual integer
   * seed. In particular it cannot retire that seed while awaiting its edge. */
  begin(&s);assert(seed(&s,1600000,1500000));
  uint32_t reference=s.reference_epoch,mapping=s.mapping_epoch;
  uint64_t revision=s.map_sequence,high=s.seed_highwater_us;
  assert(!mcu_time_ref_label_next(&s,1700000,TAI+NS,12,1,1,38,1,1,42,1));
  assert(s.pending && !s.tai_valid && s.reference_epoch==reference && s.mapping_epoch==mapping);
  assert(s.map_sequence==revision && s.seed_highwater_us==high && s.captures_used==2);
  assert(mcu_time_ref_pps(&s,2000000,2,0));
  assert(s.tai_valid && s.utc_valid && s.integer_contract_verified);
  /* The identical context mismatch after real lock still revokes promptly. */
  assert(!mcu_time_ref_label_next(&s,2100000,TAI+NS,12,2,2,38,1,1,42,1));
  revoked(&s);assert(s.reason_flags==MCU_TIME_REASON_SOURCE_RESET);
  cases++;
}
static void positive_reference_projection(void)
{
  mcu_time_ref_t s;mcu_time_ref_init(&s,7);
  wire_payload_clock_ref_t p=projected_reference(&s);
  assert(!p.tai_valid && !p.utc_valid && p.qualification==WIRE_ENUM_TIME_QUALITY_UNKNOWN);
  begin(&s);p=projected_reference(&s);
  assert(!p.tai_valid && !p.utc_valid && p.qualification==WIRE_ENUM_TIME_QUALITY_UNKNOWN);
  lock(&s);p=projected_reference(&s);
  assert(p.tai_valid && p.utc_valid && p.integer_second_qualified);
  assert(p.qualification==WIRE_ENUM_TIME_QUALITY_ESTIMATE);
  assert(!p.uncertainty_known && !p.rate_bound_known && !s.uncertainty_known);
  s.raw_qerr_ps=1;s.qerr_valid=1;p=projected_reference(&s);
  assert(p.qualification==WIRE_ENUM_TIME_QUALITY_ESTIMATE && !p.uncertainty_known);
  /* Even synthetic flags cannot create an audited total-bound input. */
  s.uncertainty_known=1;s.rate_bound_known=1;p=projected_reference(&s);
  assert(p.qualification!=WIRE_ENUM_TIME_QUALITY_TOTAL_BOUND);
  assert(p.uncertainty_known && p.rate_bound_known); /* Never rewrite flags. */
  mcu_time_ref_invalidate(&s,MCU_TIME_REASON_NO_SUPPORT);p=projected_reference(&s);
  assert(!p.utc_valid && !p.tai_valid && p.qualification==WIRE_ENUM_TIME_QUALITY_UNKNOWN);
  lock(&s);mcu_time_ref_expire(&s,3500001);p=projected_reference(&s);
  assert(!p.utc_valid && !p.tai_valid && p.qualification==WIRE_ENUM_TIME_QUALITY_UNKNOWN);
  cases++;
}
static void semantic_state_revisions(void)
{
  mcu_time_ref_t s;mcu_time_ref_init(&s,7);
  mcu_time_ref_support_t p=proof(UINT64_C(100000000));p.qualified=0;
  mcu_time_ref_support(&s,0,&p);
  uint64_t initial=s.map_sequence;
  assert(initial && !s.tai_valid && !s.integer_contract_verified);
  mcu_time_ref_support(&s,1,&p);assert(s.map_sequence==initial);
  assert(!mcu_time_ref_pps(&s,1000000,1,0));
  mcu_time_ref_invalidate(&s,MCU_TIME_REASON_SOURCE_RESET);
  assert(s.state==MCU_TIME_FAULT);
  uint64_t fault=s.map_sequence;uint32_t ref=s.reference_epoch,mapping=s.mapping_epoch;
  wire_payload_clock_ref_t before=projected_reference(&s);
  uint64_t deadline=s.support_expires_tick_us,anchor=s.anchor_tick_us;
  /* Actual failure: FAULT -> ACQUIRING in the same source/reference epochs
   * used to publish a different state under the identical map sequence. */
  assert(!mcu_time_ref_pps(&s,2000000,2,0));
  assert(s.state==MCU_TIME_ACQUIRING && s.map_sequence==fault+1);
  assert(s.reference_epoch==ref && s.mapping_epoch==mapping);
  assert(s.source_epoch==11 && !s.integer_contract_verified && !s.tai_valid);
  wire_payload_clock_ref_t after=projected_reference(&s);
  assert(before.state==MCU_TIME_FAULT && after.state==MCU_TIME_ACQUIRING);
  assert(before.map_sequence!=after.map_sequence && before.source_epoch==after.source_epoch);
  assert(before.reference_epoch==after.reference_epoch && before.mapping_epoch==after.mapping_epoch);
  assert(!before.integer_second_qualified && !after.integer_second_qualified);
  uint64_t acquiring=s.map_sequence;
  assert(!mcu_time_ref_pps(&s,3000000,3,0));
  assert(s.map_sequence==acquiring && s.support_expires_tick_us==deadline);
  assert(s.anchor_tick_us==anchor); /* Diagnostic PPS never renews an old map. */
  mcu_time_ref_invalidate(&s,MCU_TIME_REASON_NO_SUPPORT);
  fault=s.map_sequence;ref=s.reference_epoch;mapping=s.mapping_epoch;
  mcu_time_ref_invalidate(&s,MCU_TIME_REASON_NO_SUPPORT);
  assert(s.map_sequence==fault && s.reference_epoch==ref && s.mapping_epoch==mapping);
  /* A real context change is distinct from a reason-only diagnostic. */
  p.source_epoch++;mcu_time_ref_support(&s,3000001,&p);
  assert(s.map_sequence!=fault && s.state==MCU_TIME_FAULT && !s.tai_valid);
  after=projected_reference(&s);assert(after.source_epoch==12 && after.map_sequence==s.map_sequence);
  ref=s.reference_epoch;mapping=s.mapping_epoch;
  p.config_epoch++;mcu_time_ref_support(&s,3000002,&p);
  assert(s.reference_epoch!=ref && s.mapping_epoch!=mapping);
  fault=s.map_sequence;mcu_time_ref_support(&s,3000003,&p);assert(s.map_sequence==fault);
  /* All revision paths skip wire zero. This is local serialization safety;
   * the unchanged host still requires a new domain after uint64 exhaustion. */
  s.map_sequence=UINT64_MAX;
  assert(!mcu_time_ref_pps(&s,4000000,4,0));assert(s.map_sequence==1);
  lock(&s);s.map_sequence=UINT64_MAX;
  assert(mcu_time_ref_pps(&s,3000000,3,0));assert(s.map_sequence==1);
  lock(&s);s.map_sequence=UINT64_MAX;
  assert(mcu_time_ref_label_next(&s,2100000,TAI+NS,11,1,1,37,1,0,0,1));
  assert(s.map_sequence==1);
  /* The serialized validity endpoint is mapping semantics too. Independently
   * fresh support can change that endpoint; a diagnostic refresh above the
   * existing anchor cap must not revise or renew the published map. */
  lock(&s);p=proof(2300000);fault=s.map_sequence;
  mcu_time_ref_support(&s,2100000,&p);after=projected_reference(&s);
  assert(after.valid_until_tick_us==2300000 && s.map_sequence!=fault);
  fault=s.map_sequence;p.expires_tick_us=2400000;
  mcu_time_ref_support(&s,2100001,&p);after=projected_reference(&s);
  assert(after.valid_until_tick_us==2400000 && after.map_sequence!=fault);
  p.expires_tick_us=6000000;mcu_time_ref_support(&s,2100002,&p);
  fault=s.map_sequence;before=projected_reference(&s);p.expires_tick_us=7000000;
  mcu_time_ref_support(&s,2100003,&p);after=projected_reference(&s);
  assert(after.valid_until_tick_us==before.valid_until_tick_us && after.map_sequence==fault);
  cases++;
}
static void counter_and_sequence_wrap(void)
{
  mcu_time_ref_t s;mcu_time_ref_init(&s,7);mcu_time_ref_support_t p=proof(UINT64_MAX);
  mcu_time_ref_support(&s,0,&p);uint64_t start=UINT64_C(0x100000000)+900000;
  assert(!mcu_time_ref_pps(&s,start,UINT32_MAX-1U,0));
  assert(!mcu_time_ref_pps(&s,start+1000000,UINT32_MAX,0));
  assert(seed(&s,start+1600000,start+1500000));
  assert(mcu_time_ref_pps(&s,start+2000000,0,0));
  assert(s.pps_sequence==0 && s.anchor_tick_us>UINT32_MAX);
  assert(mcu_time_ref_pps(&s,start+3000000,1,0));
  /* Near uint64 maximum: no wrap-by-add expiry or inverse arithmetic. */
  mcu_time_ref_init(&s,7);p=proof(UINT64_MAX);mcu_time_ref_support(&s,0,&p);
  start=UINT64_MAX-4000000;
  assert(!mcu_time_ref_pps(&s,start,0,0));assert(!mcu_time_ref_pps(&s,start+1000000,1,0));
  assert(seed(&s,start+1600000,start+1500000));assert(mcu_time_ref_pps(&s,start+2000000,2,0));
  int64_t tai;uint64_t tick;
  assert(mcu_time_ref_evaluate(&s,start+2500000,&tai));
  assert(mcu_time_ref_inverse(&s,TAI+NS+NS/2,&tick) && tick==start+2500000);
  assert(!mcu_time_ref_pps(&s,0,3,0));revoked(&s);
  cases++;
}
static void label_ordering(void)
{
  for(unsigned order=0;order<2;++order) {
    mcu_time_ref_t s;begin(&s);
    /* A valid TIMTP may precede the host seed and need not recur after it. */
    assert(!mcu_time_ref_label_next(&s,1100000,TAI+NS,11,1,1,37,1,0,0,1));
    assert(seed(&s,1600000,1500000));
    mcu_time_ref_support_t p=proof(20000000);
    uint64_t pending_m2=s.pending_received_us;
    mcu_time_ref_support(&s,1700000,&p);
    assert(s.pending && s.pending_received_us==pending_m2);
    assert(mcu_time_ref_pps(&s,2000000,2,0));
    if(order==0) {
      assert(mcu_time_ref_label_next(&s,3000000,TAI+2*NS,11,2,2,37,1,0,0,1));
      assert(mcu_time_ref_pps(&s,3000000,3,0));
    } else {
      assert(mcu_time_ref_pps(&s,3000000,3,0));
      assert(mcu_time_ref_label_next(&s,3000000,TAI+2*NS,11,2,2,37,1,0,0,1));
    }
    assert(s.tai_valid && s.anchor_tai_ns==TAI+2*NS);
    uint64_t map=s.map_sequence,expiry=s.support_expires_tick_us;
    uint32_t ref=s.reference_epoch;
    assert(!mcu_time_ref_label_next(&s,3100000,TAI+NS,11,3,3,37,1,0,0,1));
    assert(s.map_sequence==map && s.reference_epoch==ref && s.support_expires_tick_us==expiry);
  }
  cases++;
}
static void arithmetic_limits(void)
{
  mcu_time_ref_t s;begin(&s);
  int64_t second=INT64_MAX/NS-1;
  assert(mcu_time_ref_coarse_seed(&s,1600000,1500000,(second-37)*NS,0,7,11,22));
  assert(mcu_time_ref_pps(&s,2000000,2,0));
  assert(s.anchor_tai_ns==INT64_MAX/NS*NS);
  int64_t tai;
  assert(mcu_time_ref_evaluate(&s,2854775,&tai));
  assert(!mcu_time_ref_evaluate(&s,2854776,&tai));
  assert(!mcu_time_ref_pps(&s,3000000,3,0));
  revoked(&s);assert(s.reason_flags==MCU_TIME_REASON_OVERFLOW);
  /* A stale PPS cannot be revived by merely refreshing external support. */
  lock(&s);mcu_time_ref_support_t p=proof(10000000);
  mcu_time_ref_support(&s,3500001,&p);revoked(&s);
  cases++;
}
static void gps_epoch_seed_domain(void)
{
  const int64_t epoch=INT64_C(315964800)*NS;
  const int64_t lower[]={epoch-NS,epoch-1,epoch,epoch+1,epoch+NS-1};
  for(unsigned i=0;i<sizeof(lower)/sizeof(lower[0]);++i) {
    mcu_time_ref_t s;begin(&s);
    uint32_t ref=s.reference_epoch;uint64_t map=s.map_sequence;
    int accepted=mcu_time_ref_coarse_seed(&s,1600000,1500000,lower[i],0,7,11,22);
    assert(accepted==(i>=2));
    if(i<2) {
      assert(!s.pending && !s.seed_seen && !s.seed_highwater_us);
      assert(s.reference_epoch==ref && s.map_sequence==map);
      assert(!mcu_time_ref_pps(&s,2000000,2,0));
      assert(!s.tai_valid && !s.integer_contract_verified);
      /* A rejected domain does not consume core high-water; caller's once
       * ledger independently consumes the rejected request identity. */
      assert(mcu_time_ref_coarse_seed(&s,2100000,1500000,epoch,0,7,11,22));
      assert(s.tai_valid && s.anchor_tai_ns==epoch+38*NS);
    } else {
      assert(s.pending && mcu_time_ref_pps(&s,2000000,2,0));
      assert(s.anchor_tai_ns==epoch+38*NS);
    }
  }
  cases++;
}
int main(void)
{
  startup_and_absolute_arithmetic();ordinary_seed_and_continuation();
  seed_after_following_edge();same_second_closed_interval();middle_quarter_guard();
  period_and_capture_faults();seed_replay_and_ttl();support_and_epoch_gates();
  freshness_and_expiry();absolute_labels_and_nonrenewal();unqualified_labels_preserve_acquisition();positive_reference_projection();semantic_state_revisions();counter_and_sequence_wrap();
  label_ordering();arithmetic_limits();gps_epoch_seed_domain();
  printf("mcu time: %u groups passed (production PPS integer seed, support, nonrenewal, absolute labels, overflow/wrap)\n",cases);
  return 0;
}
