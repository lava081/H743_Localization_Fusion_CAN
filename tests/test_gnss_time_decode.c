#include "gnss_time_decode.h"
#include "wire_v3.h"
#include "telemetry_v3.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define NS INT64_C(1000000000)
#define GPS_BASE (INT64_C(315964800)+INT64_C(2441)*604800)
#define UTC_BASE ((GPS_BASE-18)*NS)
#define TAI_BASE ((GPS_BASE+19)*NS)
static uint64_t clock_now;
static uint64_t clock_read(void){return clock_now;}
static void feed(f9p_id_t id,uint8_t cls,uint8_t msg,const uint8_t *p,unsigned n)
{
  uint8_t frame[128]={0xb5,0x62,cls,msg,(uint8_t)n,(uint8_t)(n>>8)};
  assert(n+8<=sizeof(frame));memcpy(frame+6,p,n);uint8_t a=0,b=0;
  for(unsigned i=2;i<n+6;++i){a+=frame[i];b+=a;}
  frame[n+6]=a;frame[n+7]=b;
  for(unsigned i=0;i<n+8;++i)zed_f9p_rx_byte(id,frame[i],(uint32_t)(clock_now/1000));
}
static void gps_payload(uint8_t *gps,uint32_t tow)
{
  memset(gps,0,16);wire_v3_write_u32(gps,tow);wire_v3_write_u16(gps+8,2441);
  gps[10]=18;gps[11]=7;wire_v3_write_u32(gps+12,40);
}
static void tp_payload(uint8_t *tp,uint32_t tow,uint8_t flags)
{
  memset(tp,0,16);wire_v3_write_u32(tp,tow);wire_v3_write_u16(tp+12,2441);tp[14]=flags;
}
static void pvt_payload(uint8_t *pvt,unsigned second)
{
  memset(pvt,0,92);wire_v3_write_u32(pvt,second*1000);
  /* GPS week2441 begins at 2026-10-17 23:59:42 UTC, GPS-UTC=18s. */
  assert(second<18);wire_v3_write_u16(pvt+4,2026);pvt[6]=10;pvt[7]=17;
  pvt[8]=23;pvt[9]=59;pvt[10]=(uint8_t)(42+second);pvt[11]=7;
}
static void ls_payload(uint8_t *ls,uint32_t tow)
{memset(ls,0,24);wire_v3_write_u32(ls,tow);ls[9]=18;ls[23]=3;}
static mcu_time_ref_support_t read_proof(void)
{
  mcu_time_ref_support_t proof;assert(gnss_time_decode_support(F9P_A,clock_now,&proof));
  proof.counter_epoch=1;proof.config_epoch=22;
  assert(proof.source_epoch==1 && proof.tai_minus_utc_s==37 && proof.leap_state==0);
  return proof;
}
static void scenario(mcu_time_ref_t *ref,int want_seed,uint8_t tp_flags)
{
  mcu_time_ref_init(ref,1);zed_f9p_init();gnss_time_decode_init();gnss_time_decode_bind(ref);
  zed_f9p_set_clock(clock_read);zed_f9p_set_observer(gnss_time_decode_observe);
  assert(!mcu_time_ref_pps(ref,0,0,0));
  uint8_t gps[16],tp[16],ls[24],pvt[92];
  for(unsigned pulse=0;pulse<6;++pulse) {
    clock_now=(uint64_t)pulse*1000000+100000;
    tp_payload(tp,(pulse+1)*1000,tp_flags);feed(F9P_A,0x0d,1,tp,16); /* TP before GPS. */
    clock_now+=1000;ls_payload(ls,pulse*1000);feed(F9P_A,1,0x26,ls,24);
    clock_now+=1000;gps_payload(gps,pulse*1000);feed(F9P_A,1,0x20,gps,16);
    clock_now+=1000;pvt_payload(pvt,pulse);feed(F9P_A,1,7,pvt,92);
    mcu_time_ref_support_t proof=read_proof();mcu_time_ref_support(ref,clock_now,&proof);
    uint64_t cohort_deadline=proof.expires_tick_us;
    assert(cohort_deadline==(uint64_t)pulse*1000000+2100000);
    for(unsigned sub=1;sub<=8;++sub) {
      clock_now=(uint64_t)pulse*1000000+100000+sub*100000;
      gps_payload(gps,pulse*1000+sub*100);feed(F9P_A,1,0x20,gps,16);
      proof=read_proof();assert(proof.expires_tick_us==cohort_deadline);
      mcu_time_ref_support(ref,clock_now,&proof);
      if(want_seed && pulse==2 && sub==5) {
        assert(mcu_time_ref_coarse_seed(ref,clock_now,2500000,UTC_BASE+2*NS+400000000,
          200000000,1,1,22));
        assert(ref->pending && !ref->tai_valid);
      }
    }
    (void)mcu_time_ref_pps(ref,(uint64_t)(pulse+1)*1000000,pulse+1,0);
    if(!want_seed || pulse<2)assert(!ref->tai_valid && !ref->integer_contract_verified);
    else assert(ref->tai_valid && ref->utc_valid && ref->integer_contract_verified);
  }
  assert(gnss_time_decode_latest(F9P_A)->gps_sequence==54);
  if(want_seed)assert(ref->anchor_tai_ns==TAI_BASE+6*NS && ref->anchor_tick_us==6000000);
}
static void cold_start_timels_half_week(void)
{
  /* Reproduce Oct30 RAM: first unqualified LS iTOW16000, later current
   * TIMEGPS/PVT iTOW447498000, week2442, fractional UTC236802ns. The real
   * receiver's later LS flags were hidden by the early return; flags3 here
   * are an explicit valid test input, never an assumption about hardware. */
  mcu_time_ref_t ref;mcu_time_ref_init(&ref,1);zed_f9p_init();gnss_time_decode_init();
  gnss_time_decode_bind(&ref);zed_f9p_set_clock(clock_read);
  zed_f9p_set_observer(gnss_time_decode_observe);
  uint8_t gps[16],pvt[92],ls[24],tp[16];
  clock_now=16798674;ls_payload(ls,16000);ls[23]=0;feed(F9P_A,1,0x26,ls,24);
  assert(gnss_time_decode_latest(F9P_A)->ls_tow_ms==16000);
  assert(!gnss_time_decode_latest(F9P_A)->ls_valid);
  clock_now=97089123228;
  gps_payload(gps,447498000);wire_v3_write_u16(gps+8,2442);wire_v3_write_u32(gps+4,236802);
  memset(pvt,0,sizeof(pvt));wire_v3_write_u32(pvt,447498000);
  wire_v3_write_u16(pvt+4,2026);pvt[6]=10;pvt[7]=30;pvt[8]=4;pvt[9]=18;
  pvt[11]=7;wire_v3_write_u32(pvt+16,236802);
  feed(F9P_A,1,7,pvt,92);clock_now+=2004;feed(F9P_A,1,0x20,gps,16);
  ls_payload(ls,447498000);clock_now+=3587;feed(F9P_A,1,0x26,ls,24);
  tp_payload(tp,447499000,0x1a);wire_v3_write_u16(tp+12,2442);
  clock_now+=1255;feed(F9P_A,0x0d,1,tp,16);
  mcu_time_ref_support_t proof;
  assert(gnss_time_decode_support(F9P_A,clock_now,&proof));
  assert(proof.tai_minus_utc_s==37 && !ref.tai_valid && !ref.utc_valid);
  const gnss_time_decode_t *s=gnss_time_decode_latest(F9P_A);
  assert(s->ls_reference_qualified && s->ls_resync_count==1 && !s->ls_resync_pending);
  assert(s->ls_raw_tow_ms==447498000 && s->ls_raw_valid_flags==3 && s->ls_raw_count==2);
  uint64_t received=s->leap_received_us,deadline=s->support_expires_us;
  clock_now+=1000;feed(F9P_A,1,0x26,ls,24);
  assert(s->leap_received_us==received && s->support_expires_us==deadline);
  assert(s->ls_raw_received_us==clock_now && s->ls_raw_disposition==2);
  /* A real regression after qualification cannot use startup recovery. */
  ls_payload(ls,447497000);clock_now+=1000;feed(F9P_A,1,0x26,ls,24);
  assert(!gnss_time_decode_support(F9P_A,clock_now,&proof));
  assert(!s->ls_valid && s->ls_tow_ms==447498000 && s->ls_resync_count==1);
  assert(ref.reason_flags&MCU_TIME_REASON_TIME_JUMP);
  zed_f9p_reset_stream(F9P_A);
  assert(!s->ls_reference_qualified && !s->ls_candidate_seen && !s->ls_raw_count);
}
static void restart_bad_ls(mcu_time_ref_t *ref)
{
  mcu_time_ref_init(ref,1);zed_f9p_init();gnss_time_decode_init();gnss_time_decode_bind(ref);
  zed_f9p_set_clock(clock_read);zed_f9p_set_observer(gnss_time_decode_observe);
  uint8_t ls[24];clock_now=16798674;ls_payload(ls,16000);ls[23]=0;
  feed(F9P_A,1,0x26,ls,24);clock_now=97089123000;
}
static void real_gps(uint32_t tow)
{
  uint8_t p[16];gps_payload(p,tow);wire_v3_write_u16(p+8,2442);
  wire_v3_write_u32(p+4,236802);feed(F9P_A,1,0x20,p,16);
}
static void real_pvt(uint32_t tow,int32_t nano_delta)
{
  uint8_t p[92]={0};wire_v3_write_u32(p,tow);wire_v3_write_u16(p+4,2026);
  p[6]=10;p[7]=30;p[8]=4;p[9]=18;p[10]=(uint8_t)((tow-447498000)/1000);
  p[11]=7;wire_v3_write_u32(p+16,(uint32_t)(236802+nano_delta));
  feed(F9P_A,1,7,p,92);
}
static void startup_ls_order_and_gates(void)
{
  mcu_time_ref_t ref;uint8_t ls[24];mcu_time_ref_support_t proof;
  /* Reject every missing or reserved validity bit, bad version, leap change,
   * offset mismatch, and invalid iTOW. Raw fields still expose the packet. */
  for(unsigned fault=0;fault<10;++fault) {
    restart_bad_ls(&ref);real_gps(447498000);real_pvt(447498000,0);
    ls_payload(ls,447498000);
    if(fault<4)ls[23]=(uint8_t[]){0,1,2,7}[fault];
    else if(fault==4)ls[4]=1;
    else if(fault==5)ls[11]=1;
    else if(fault==6)ls[11]=255;
    else if(fault==7)ls[9]=17;
    else if(fault==8)wire_v3_write_u32(ls,604800000);
    else {clock_now+=2000001;} /* stale navigation */
    feed(F9P_A,1,0x26,ls,24);
    const gnss_time_decode_t *s=gnss_time_decode_latest(F9P_A);
    assert(!s->ls_resync_count && !s->ls_reference_qualified && s->ls_tow_ms==16000);
    assert(s->ls_raw_valid_flags==ls[23] && s->ls_raw_received_us==clock_now);
    assert(!gnss_time_decode_support(F9P_A,clock_now,&proof));
    assert(!ref.tai_valid && !ref.utc_valid && !ref.integer_contract_verified);
  }
  /* LS before same-epoch PVT: one candidate survives ordering, while its
   * duplicate never renews the independent original receive timestamp. */
  restart_bad_ls(&ref);real_gps(447498000);ls_payload(ls,447498000);
  clock_now+=1000;feed(F9P_A,1,0x26,ls,24);
  const gnss_time_decode_t *s=gnss_time_decode_latest(F9P_A);
  uint64_t first=clock_now;assert(s->ls_resync_pending && s->ls_resync_count==0);
  clock_now+=500000;feed(F9P_A,1,0x26,ls,24);
  assert(s->ls_candidate_received_us==first && s->ls_resync_pending);
  clock_now+=1000;real_pvt(447498000,0);
  assert(s->ls_resync_count==1 && s->ls_reference_qualified && s->leap_received_us==first);
  assert(!gnss_time_decode_support(F9P_A,clock_now,&proof)); /* still no TP */
  assert(!ref.tai_valid && !ref.utc_valid && !ref.qerr_valid);
  /* LS before GPS as well: previous navigation only permits the next second;
   * the candidate must wait for fresh, matching GPS+PVT absolute UTC. */
  restart_bad_ls(&ref);real_gps(447498000);real_pvt(447498000,0);
  ls_payload(ls,447499000);clock_now+=1000;feed(F9P_A,1,0x26,ls,24);
  assert(s->ls_resync_pending && !s->ls_resync_count);
  clock_now+=1000;real_pvt(447499000,0);assert(!s->ls_resync_count);
  clock_now+=1000;real_gps(447499000);
  assert(s->ls_resync_count==1 && s->ls_tow_ms==447499000);
  /* Calendar UTC disagreement cannot bootstrap support. It must be replaced
   * by an independently valid matching observation before candidate expiry. */
  restart_bad_ls(&ref);real_gps(447498000);real_pvt(447498000,200001);
  ls_payload(ls,447498000);clock_now+=1000;feed(F9P_A,1,0x26,ls,24);
  assert(s->ls_resync_pending && !s->ls_resync_count);
  clock_now+=1000;real_pvt(447498000,0);assert(s->ls_resync_count==1);
  /* Expiry plus a duplicate cannot rearm or refresh the original candidate. */
  restart_bad_ls(&ref);real_gps(447498000);ls_payload(ls,447498000);
  clock_now+=1000;feed(F9P_A,1,0x26,ls,24);first=clock_now;
  clock_now+=2000001;real_pvt(447498000,0);
  assert(!s->ls_resync_pending && !s->ls_resync_count);
  feed(F9P_A,1,0x26,ls,24);
  assert(!s->ls_resync_pending && s->ls_candidate_received_us==first);
  /* An explicitly invalid new LS cancels the pending candidate. */
  restart_bad_ls(&ref);real_gps(447498000);ls_payload(ls,447498000);
  clock_now+=1000;feed(F9P_A,1,0x26,ls,24);assert(s->ls_resync_pending);
  ls[23]=1;clock_now+=1000;feed(F9P_A,1,0x26,ls,24);
  assert(!s->ls_resync_pending);real_pvt(447498000,0);assert(!s->ls_resync_count);
  /* Unqualified candidate history cannot promote replayed or arbitrary
   * future iTOW; fresh GPS and PVT must be the identical epoch. */
  restart_bad_ls(&ref);real_gps(447498000);real_pvt(447498000,0);
  ls_payload(ls,447500000);feed(F9P_A,1,0x26,ls,24);
  assert(!s->ls_resync_pending && !s->ls_resync_count);
  /* Original week-rollover monotonic admission remains unchanged. */
  gnss_time_decode_init();ls_payload(ls,604799000);feed(F9P_A,1,0x26,ls,24);
  clock_now+=1000;ls_payload(ls,0);feed(F9P_A,1,0x26,ls,24);
  assert(s->ls_seen && s->ls_tow_ms==0 && s->leap_received_us==clock_now);
  assert(!s->ls_reference_qualified && !s->ls_resync_count);
}
int main(void)
{
  mcu_time_ref_t ref;scenario(&ref,0,2);
  assert(ref.state==MCU_TIME_ACQUIRING && !ref.tai_valid && !ref.integer_contract_verified);
  /* Config/UTC cohorts and repeated phase agreement never invent a D or seed. */
  scenario(&ref,1,2);assert(!ref.uncertainty_known && !ref.rate_bound_known);
  uint8_t gps[16],tp[16],pvt[92],ls[24];gps_payload(gps,5800);
  uint64_t received=gnss_time_decode_latest(F9P_A)->gps_received_us;
  uint64_t deadline=gnss_time_decode_latest(F9P_A)->support_expires_us;
  clock_now=6001000;feed(F9P_A,1,0x20,gps,16);
  assert(gnss_time_decode_latest(F9P_A)->gps_received_us==received);
  assert(gnss_time_decode_latest(F9P_A)->support_expires_us==deadline);
  uint64_t seq=ref.timtp_sequence;
  gps_payload(gps,6000);tp_payload(tp,7000,2);clock_now=6100000;
  feed(F9P_B,1,0x20,gps,16);feed(F9P_B,0x0d,1,tp,16);
  assert(ref.timtp_sequence==seq && ref.tai_valid); /* B cannot label A PA15. */
  tp[14]=0x22;feed(F9P_B,0x0d,1,tp,16);
  assert(ref.timtp_sequence==seq && ref.tai_valid); /* B fault stays local. */
  /* Old TP/LS replays cannot advance receive times or support deadlines. */
  uint64_t tp_received=gnss_time_decode_latest(F9P_A)->tp_received_us;
  uint64_t ls_received=gnss_time_decode_latest(F9P_A)->leap_received_us;
  tp_payload(tp,5000,2);feed(F9P_A,0x0d,1,tp,16);
  ls_payload(ls,5000);feed(F9P_A,1,0x26,ls,24);
  assert(gnss_time_decode_latest(F9P_A)->tp_received_us==tp_received);
  assert(gnss_time_decode_latest(F9P_A)->leap_received_us==ls_received);
  assert(gnss_time_decode_latest(F9P_A)->support_expires_us==deadline);
  /* Delay the next new TP until after its named edge, while TIMEGPS already
   * names a later navigation epoch. Absolute matching must keep the integer. */
  clock_now=6900000;gps_payload(gps,6800);feed(F9P_A,1,0x20,gps,16);
  assert(mcu_time_ref_pps(&ref,7000000,7,0));
  clock_now=7010000;tp_payload(tp,7000,2);feed(F9P_A,0x0d,1,tp,16);
  assert(ref.timtp_sequence>seq && ref.anchor_tai_ns==TAI_BASE+7*NS);
  uint64_t map=ref.map_sequence;seq=ref.timtp_sequence;
  clock_now=7011000;feed(F9P_A,0x0d,1,tp,16);
  gnss_time_decode_verify_label(clock_now);
  assert(ref.timtp_sequence==seq && ref.map_sequence==map);
  assert(gnss_time_decode_latest(F9P_A)->support_expires_us==deadline);
  mcu_time_ref_support_t proof;
  assert(gnss_time_decode_support(F9P_A,deadline-1,&proof));
  assert(!gnss_time_decode_support(F9P_A,deadline,&proof));
  clock_now=7030000;gps_payload(gps,7000);feed(F9P_A,1,0x20,gps,16);
  tp_payload(tp,8000,0x12);wire_v3_write_u32(tp+8,UINT32_MAX-6U);
  feed(F9P_A,0x0d,1,tp,16);
  assert(ref.tai_valid && !ref.qerr_valid && ref.raw_qerr_ps==-7 && ref.anchor_tai_ns==TAI_BASE+7*NS);
  /* qErrInvalid does not revoke integer support or supply a total bound. */
  assert(gnss_time_decode_support(F9P_A,clock_now,&proof));
  pvt_payload(pvt,7);feed(F9P_A,1,7,pvt,92);
  ls_payload(ls,7000);feed(F9P_A,1,0x26,ls,24);
  assert(gnss_time_decode_support(F9P_A,clock_now,&proof));
  proof.counter_epoch=1;proof.config_epoch=22;
  mcu_time_ref_support(&ref,clock_now,&proof);
  assert(ref.tai_valid && ref.integer_contract_verified && !ref.qerr_valid);
  assert(!ref.uncertainty_known && !ref.rate_bound_known);
  int64_t tai;assert(gnss_time_decode_measurement(F9P_A,7000,clock_now,&tai));
  assert(!gnss_time_decode_measurement(F9P_A,6000,clock_now,&tai));
  assert(!gnss_time_decode_measurement(F9P_A,7000,clock_now+2000001,&tai));
  /* Explicit unlocked TP revokes immediately, independent of reporting. */
  tp[14]=0x22;clock_now=7040000;feed(F9P_A,0x0d,1,tp,16);
  assert(!ref.tai_valid && !ref.integer_contract_verified);
  assert(!gnss_time_decode_support(F9P_A,clock_now,&proof));
  /* A complete fresh cohort can recover support, but cannot reuse the seed. */
  clock_now=8400000;gps_payload(gps,8000);feed(F9P_A,1,0x20,gps,16);
  tp_payload(tp,9000,2);feed(F9P_A,0x0d,1,tp,16);
  ls_payload(ls,8000);feed(F9P_A,1,0x26,ls,24);
  pvt_payload(pvt,8);feed(F9P_A,1,7,pvt,92);
  assert(gnss_time_decode_support(F9P_A,clock_now,&proof));
  assert(!ref.tai_valid && !ref.integer_contract_verified);
  /* A bad calendar or leap must clear support; a new epoch clears everything. */
  pvt[7]=32;feed(F9P_A,1,7,pvt,92);
  assert(!gnss_time_decode_support(F9P_A,clock_now,&proof));
  pvt_payload(pvt,8);feed(F9P_A,1,7,pvt,92);
  assert(gnss_time_decode_support(F9P_A,clock_now,&proof));
  wire_v3_write_u32(ls,8100);ls[11]=1;feed(F9P_A,1,0x26,ls,24);
  assert(!gnss_time_decode_support(F9P_A,clock_now,&proof));
  zed_f9p_reset_stream(F9P_A);
  assert(!ref.tai_valid && !gnss_time_decode_latest(F9P_A)->gps_valid);
  /* Actual deployed TIM-TP flags0x1a: GPS grid, UTC available, RAIM active,
   * qErrInvalid. Healthy lock + independent seed must still establish TAI. */
  scenario(&ref,0,0x1a);assert(!ref.tai_valid);
  scenario(&ref,1,0x1a);
  assert(ref.tai_valid && ref.utc_valid && !ref.qerr_valid);
  wire_payload_clock_ref_t output;telemetry_v3_clock_ref(&output,&ref);
  assert(output.qualification==1 && output.tai_valid && !output.qerr_valid);
  assert(!output.uncertainty_known && !output.rate_bound_known);
  assert(!ref.uncertainty_known && !ref.rate_bound_known);
  tp_payload(tp,7000,0x3a);clock_now=6100000;feed(F9P_A,0x0d,1,tp,16);
  assert(!ref.tai_valid && !ref.integer_contract_verified);
  cold_start_timels_half_week();
  startup_ls_order_and_gates();
  puts("GNSS time: real UBX parser, TP/GPS ordering, 9Hz TIMEGPS with stable cohort deadlines, no implicit seed, coarse seed, delayed absolute labels, duplicate/unlocked/leap/calendar and source gates passed");
  return 0;
}
