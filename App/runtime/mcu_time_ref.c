#include "mcu_time_ref.h"
#include <limits.h>
#include <string.h>
#define NS_PER_SECOND INT64_C(1000000000)
static void advance_map_sequence(mcu_time_ref_t *s)
{
  if(++s->map_sequence==0)s->map_sequence=1;
}
static void set_state(mcu_time_ref_t *s,uint8_t state)
{
  if(s->state==state)return;
  s->state=state;advance_map_sequence(s);
}
static void clear_mapping(mcu_time_ref_t *s)
{
  s->tai_valid=0;s->utc_valid=0;s->pending=0;s->streak=0;
  s->integer_contract_verified=0;s->anchors_used=0;s->captures_used=0;
  s->uncertainty_known=0;s->rate_bound_known=0;s->qerr_valid=0;
}
void mcu_time_ref_init(mcu_time_ref_t *s,uint32_t epoch)
{
  memset(s,0,sizeof(*s));s->counter_epoch=epoch;s->reference_epoch=1;s->mapping_epoch=1;
  s->leap_state=2;s->state=MCU_TIME_UNSYNCED;
  s->reason_flags=MCU_TIME_REASON_NO_PPS|MCU_TIME_REASON_NO_LABEL;
}
void mcu_time_ref_invalidate(mcu_time_ref_t *s,uint32_t reason)
{
  if(s->state!=MCU_TIME_FAULT || s->reason_flags!=reason || s->pending ||
      s->tai_valid || s->captures_used) {
    s->reference_epoch++;s->mapping_epoch++;
    /* set_state publishes a state change; a repeated-state revocation still
     * needs a revision when it retires pending/capture/mapping evidence. */
    if(s->state==MCU_TIME_FAULT)advance_map_sequence(s);
  }
  clear_mapping(s);set_state(s,MCU_TIME_FAULT);s->reason_flags=reason;
  /* seed_seen/highwater survive every revocation in this counter domain. */
}
static int supported(const mcu_time_ref_t *s,uint64_t now)
{return s->support_qualified && now<s->support_expires_tick_us;}
static uint64_t projected_valid_until(const mcu_time_ref_t *s)
{
  /* Exact existing CLOCK_REF projection in Core/Src/main.c. Updating a support
   * observation only revises the map when its published interval changes. */
  uint64_t end=s->anchor_tick_us+MCU_TIME_FRESH_US;
  return s->support_expires_tick_us<end?s->support_expires_tick_us:end;
}
void mcu_time_ref_support(mcu_time_ref_t *s,uint64_t now,const mcu_time_ref_support_t *p)
{
  mcu_time_ref_expire(s,now);
  if(!p) {
    if(s->support_qualified || s->pending || s->tai_valid)
      mcu_time_ref_invalidate(s,MCU_TIME_REASON_NO_SUPPORT);
    s->support_qualified=0;return;
  }
  uint8_t changed=s->support_seen && (s->source_epoch!=p->source_epoch ||
    s->config_epoch!=p->config_epoch || s->tai_minus_utc_s!=p->tai_minus_utc_s ||
    s->leap_state!=p->leap_state);
  uint8_t context_changed=s->source_epoch!=p->source_epoch ||
    s->config_epoch!=p->config_epoch || s->tai_minus_utc_s!=p->tai_minus_utc_s ||
    s->leap_state!=p->leap_state;
  uint64_t prior_sequence=s->map_sequence;
  uint64_t prior_valid_until=projected_valid_until(s);
  uint8_t valid=p->qualified && p->counter_epoch==s->counter_epoch &&
    now<p->expires_tick_us && p->leap_state==0 &&
    p->tai_minus_utc_s>=-64 && p->tai_minus_utc_s<=128;
  if(changed || p->counter_epoch!=s->counter_epoch) {
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_SOURCE_RESET);
    /* A new source/config must revoke its epoch even if the previous state
     * was already FAULT with the same cause and no retained observations. */
    if(changed && s->map_sequence==prior_sequence) {
      s->reference_epoch++;s->mapping_epoch++;advance_map_sequence(s);
    }
  }
  else if((!valid && (s->support_qualified || s->pending || s->tai_valid)) ||
      (!s->support_qualified && valid && s->captures_used))
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_NO_SUPPORT);
  if(changed) {s->timegps_sequence=0;s->timtp_sequence=0;}
  s->support_seen=1;s->support_qualified=valid;
  s->source_epoch=p->source_epoch;s->config_epoch=p->config_epoch;
  s->support_expires_tick_us=p->expires_tick_us;
  s->tai_minus_utc_s=p->tai_minus_utc_s;s->leap_state=p->leap_state;
  s->utc_available=valid;
  /* Initial context, or a new source while already faulted and empty, can
   * change the published semantics without a state transition. Diagnostics
   * alone must never advance the revision or refresh an old mapping. */
  if((context_changed || projected_valid_until(s)!=prior_valid_until) &&
      s->map_sequence==prior_sequence)advance_map_sequence(s);
}
int mcu_time_ref_gps_tai(int32_t week,uint32_t tow_ms,int32_t frac,int64_t *out)
{
  if(!out || week<0 || week>14000 || tow_ms>=604800000U || frac<=-1000000000 || frac>=1000000000)return 0;
  int64_t seconds=INT64_C(315964800)+(int64_t)week*604800+19;
  if(seconds>INT64_MAX/NS_PER_SECOND)return 0;
  int64_t base=seconds*NS_PER_SECOND;
  int64_t fraction=(int64_t)tow_ms*1000000+frac;
  if((fraction>0 && base>INT64_MAX-fraction) || (fraction<0 && base<INT64_MIN-fraction))return 0;
  *out=base+fraction;return 1;
}
static void append_anchor(mcu_time_ref_t *s,uint64_t tick,int64_t tai)
{
  if(s->anchors_used==MCU_TIME_ANCHORS) {
    for(unsigned i=1;i<MCU_TIME_ANCHORS;++i)s->anchors[i-1U]=s->anchors[i];
    s->anchors_used--;
  }
  s->anchors[s->anchors_used++]=(mcu_time_anchor_t){tick,tai};
  s->anchor_tick_us=tick;s->anchor_tai_ns=tai;
  s->period_us=s->anchors_used>1U?
    (tick-s->anchors[0].tick_us)/(s->anchors_used-1U):UINT64_C(1000000);
  if(s->streak<UINT8_MAX)s->streak++;
  advance_map_sequence(s);
}
/* 0: await next capture, 1: consumed, -1: captured pair rejected. */
static int try_seed(mcu_time_ref_t *s)
{
  if(!s->pending)return 0;
  uint64_t m2=s->pending_received_us;
  if(!s->captures_used || m2>s->captures[s->captures_used-1U])return 0;
  s->pending=0;
  if(s->captures_used!=3U)return -1;
  uint64_t prev=s->captures[1],next=s->captures[2];
  if(m2<=prev || m2>=next)return -1;
  uint64_t period=next-prev,phase=m2-prev;
  /* Each operand is <=1100000, so integer cross-products cannot overflow. */
  if(phase*4U<period || phase*4U>period*3U)return -1;
  /* A newly established integer reference has a new identity even when no
   * prior fault or mapping existed. Host acknowledgment uses this transition. */
  s->reference_epoch++;s->mapping_epoch++;
  append_anchor(s,prev,s->pending_tai_ns);
  append_anchor(s,next,s->pending_tai_ns+NS_PER_SECOND);
  s->integer_contract_verified=1;s->tai_valid=1;s->utc_valid=1;
  set_state(s,MCU_TIME_LOCKED);s->reason_flags=0;
  /* Integer alias resolution does not bound phase, cable, receiver, rate or
   * physical event error. In particular the host interval is never copied. */
  s->uncertainty_known=0;s->rate_bound_known=0;
  return 1;
}
void mcu_time_ref_expire(mcu_time_ref_t *s,uint64_t now)
{
  if(s->support_qualified && !supported(s,now)) {
    s->support_qualified=0;s->utc_available=0;
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_NO_SUPPORT);
  }
  if(s->pending && (now<s->pending_received_us ||
      now-s->pending_received_us>MCU_TIME_FRESH_US)) {
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_INTEGER_AMBIGUOUS);
  }
  if(!s->pps_seen) {
    if(s->state!=MCU_TIME_FAULT) {
      set_state(s,MCU_TIME_UNSYNCED);
      s->reason_flags=MCU_TIME_REASON_NO_PPS|MCU_TIME_REASON_NO_LABEL;
    }
    return;
  }
  if(now<s->last_edge_us || now-s->last_edge_us>MCU_TIME_FRESH_US) {
    if(s->state!=MCU_TIME_HOLDOVER) {
      mcu_time_ref_invalidate(s,now<s->last_edge_us?
        MCU_TIME_REASON_TIME_JUMP:MCU_TIME_REASON_NO_PPS);
      set_state(s,MCU_TIME_HOLDOVER);
    }
  }
}
int mcu_time_ref_coarse_seed(mcu_time_ref_t *s,uint64_t now,uint64_t m2,
  int64_t lower,uint64_t width,uint32_t counter,uint32_t source,uint32_t config)
{
  mcu_time_ref_expire(s,now);
  if(!supported(s,now) || counter!=s->counter_epoch || source!=s->source_epoch ||
      config!=s->config_epoch || now<m2 || now-m2>MCU_TIME_FRESH_US || lower<=0 ||
      width>(uint64_t)(INT64_MAX-lower) ||
      (s->seed_seen && m2<=s->seed_highwater_us) || s->pending || s->tai_valid)return 0;
  int64_t upper=lower+(int64_t)width;
  int64_t second=lower/NS_PER_SECOND;
  /* GNSS time references have no supported UTC domain before GPS epoch. */
  if(second<INT64_C(315964800) || second!=upper/NS_PER_SECOND)return 0;
  second+=(int64_t)s->tai_minus_utc_s;
  /* Both previous and next TAI anchors must fit, be positive and integer. */
  if(second<=0 || second>INT64_MAX/NS_PER_SECOND-1)return 0;
  s->seed_seen=1;s->seed_highwater_us=m2;
  s->pending=1;s->pending_received_us=m2;s->pending_tai_ns=second*NS_PER_SECOND;
  set_state(s,MCU_TIME_ACQUIRING);s->reason_flags=MCU_TIME_REASON_INTEGER_AMBIGUOUS;
  return try_seed(s)>=0;
}
int mcu_time_ref_pps(mcu_time_ref_t *s,uint64_t edge,uint32_t seq,uint8_t over)
{
  uint8_t consecutive=s->pps_seen && (uint32_t)(seq-s->pps_sequence)==1U &&
    edge>s->last_edge_us && edge-s->last_edge_us>=900000U &&
    edge-s->last_edge_us<=1100000U;
  if(s->support_qualified && !supported(s,edge)) {
    s->support_qualified=0;s->utc_available=0;
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_NO_SUPPORT);
  }
  if(s->pending && (edge<s->pending_received_us ?
      s->pending_received_us-edge>MCU_TIME_FRESH_US :
      edge-s->pending_received_us>MCU_TIME_FRESH_US))
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_INTEGER_AMBIGUOUS);
  if(s->pps_seen && !consecutive)mcu_time_ref_invalidate(s,MCU_TIME_REASON_SEQUENCE);
  if(over)mcu_time_ref_invalidate(s,MCU_TIME_REASON_OVER_CAPTURE);
  s->pps_seen=1;s->pps_sequence=seq;s->last_edge_us=edge;
  if(over)return 0;
  if(s->captures_used==3U) {
    s->captures[0]=s->captures[1];s->captures[1]=s->captures[2];s->captures_used=2;
  }
  s->captures[s->captures_used++]=edge;
  if(s->tai_valid) {
    if(s->anchor_tai_ns>INT64_MAX-NS_PER_SECOND) {
      mcu_time_ref_invalidate(s,MCU_TIME_REASON_OVERFLOW);return 0;
    }
    append_anchor(s,edge,s->anchor_tai_ns+NS_PER_SECOND);
    return 1;
  }
  if(supported(s,edge) && try_seed(s)==1)return 1;
  set_state(s,MCU_TIME_ACQUIRING);
  s->reason_flags=(s->reason_flags & (MCU_TIME_REASON_SEQUENCE|MCU_TIME_REASON_OVER_CAPTURE|
    MCU_TIME_REASON_SOURCE_RESET|MCU_TIME_REASON_TIME_JUMP|MCU_TIME_REASON_OVERFLOW)) |
    MCU_TIME_REASON_INTEGER_AMBIGUOUS | (supported(s,edge)?0U:MCU_TIME_REASON_NO_SUPPORT);
  return 0;
}
int mcu_time_ref_label_next(mcu_time_ref_t *s,uint64_t rx,int64_t tai,uint32_t epoch,
  uint64_t gps_seq,uint64_t tp_seq,int32_t offset,uint8_t utc,int16_t leap,
  int32_t qerr,uint8_t qvalid)
{
  (void)utc;
  /* TP may have been received before a later PVT completes its proof. The
   * stored event timestamp is not a backwards counter observation. */
  if(!s->pps_seen || rx>=s->last_edge_us)mcu_time_ref_expire(s,rx);
  /* Before an integer seed and qualified support, no absolute label can be
   * consumed. In particular an unset offset (zero) is not a locked context
   * against which TIM-TP's real offset may trigger SOURCE_RESET. Support/PPS
   * invalidation above still runs; labels never create or renew qualification. */
  if(!s->tai_valid || !supported(s,rx))return 0;
  if(s->support_seen && (epoch!=s->source_epoch || offset!=s->tai_minus_utc_s || leap!=0)) {
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_SOURCE_RESET);return 0;
  }
  if(tai<=0 || tai%NS_PER_SECOND ||
      !gps_seq || !tp_seq || tp_seq<=s->timtp_sequence)return 0;
  /* Old valid labels, including labels no longer retained, neither refresh
   * diagnostic sequences nor modify the seed/reference epochs. */
  if(tai<s->anchor_tai_ns)return 0;
  if(tai!=s->anchor_tai_ns &&
      (s->anchor_tai_ns>INT64_MAX-NS_PER_SECOND || tai!=s->anchor_tai_ns+NS_PER_SECOND)) {
    mcu_time_ref_invalidate(s,MCU_TIME_REASON_TIME_JUMP);return 0;
  }
  s->timegps_sequence=gps_seq;s->timtp_sequence=tp_seq;
  s->raw_qerr_ps=qerr;s->qerr_valid=qvalid!=0;advance_map_sequence(s);
  return 1;
}
int mcu_time_ref_evaluate(const mcu_time_ref_t *s,uint64_t tick,int64_t *out)
{
  if(!out || !s->tai_valid || !s->period_us || tick<s->anchor_tick_us ||
      tick-s->anchor_tick_us>MCU_TIME_FRESH_US || !supported(s,tick))return 0;
  uint64_t delta=tick-s->anchor_tick_us;
  uint64_t ns=delta*UINT64_C(1000000000)/s->period_us;
  if(ns>INT64_MAX || s->anchor_tai_ns>INT64_MAX-(int64_t)ns)return 0;
  *out=s->anchor_tai_ns+(int64_t)ns;return 1;
}
int mcu_time_ref_inverse(const mcu_time_ref_t *s,int64_t tai,uint64_t *tick)
{
  if(!s || !tick || !s->tai_valid || !s->period_us || tai<=0)return 0;
  /* Both timestamps are positive, making subtraction representable. */
  int64_t delta=tai-s->anchor_tai_ns;
  if(delta < -INT64_C(1500000000) || delta>INT64_C(1500000000))return 0;
  uint64_t magnitude=(uint64_t)(delta<0?-delta:delta)*s->period_us/UINT64_C(1000000000);
  if(delta<0) {if(s->anchor_tick_us<magnitude)return 0;*tick=s->anchor_tick_us-magnitude;}
  else {if(UINT64_MAX-s->anchor_tick_us<magnitude)return 0;*tick=s->anchor_tick_us+magnitude;}
  return supported(s,*tick);
}
