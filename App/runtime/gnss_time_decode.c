#include "gnss_time_decode.h"
#include "wire_v3.h"
#include <limits.h>
#include <string.h>
/* UBXDOC-963802114-13124 R01 / HPG1.51 / PROT27.50:
 * NAV-TIMEGPS pp165-166, TIMELS pp166-167, TIM-TP pp211-212.
 * qErrInvalid and TpNotLocked are independent TIM-TP flags: HPG1.50
 * UBXDOC-963802114-12815 R01 section3.19.2 p209. */
static gnss_time_decode_t states[2];
static mcu_time_ref_t *reference;
static int32_t signed32(const uint8_t *p)
{uint32_t x=wire_v3_read_u32(p);return x<=INT32_MAX?(int32_t)x:-1-(int32_t)(UINT32_MAX-x);}
static int32_t signed16(const uint8_t *p)
{uint16_t x=wire_v3_read_u16(p);return x<=INT16_MAX?(int32_t)x:(int32_t)x-65536;}
static int32_t signed8(uint8_t x){return x<128U?x:(int32_t)x-256;}
static int calendar_ns(const uint8_t *p,int64_t *out)
{
  uint32_t y=wire_v3_read_u16(p+4),m=p[6],d=p[7];int32_t nano=signed32(p+16);
  if(y<1980 || y>2250 || m<1 || m>12 || !d || p[8]>23 || p[9]>59 || p[10]>59 ||
      nano<=-1000000000 || nano>=1000000000)return 0;
  static const uint8_t days_month[12]={31,28,31,30,31,30,31,31,30,31,30,31};
  uint8_t leap=y%4U==0 && (y%100U!=0 || y%400U==0);
  uint32_t max=days_month[m-1U]+(m==2U && leap?1U:0U);if(d>max)return 0;
  uint32_t previous=y-1U;
  int64_t days=(int64_t)previous*365+previous/4U-previous/100U+previous/400U-719162;
  for(unsigned i=1;i<m;++i)days+=days_month[i-1U]+(i==2U && leap?1U:0U);
  days+=d-1U;
  *out=(days*86400+p[8]*3600+p[9]*60+p[10])*INT64_C(1000000000)+nano;return 1;
}
static int fresh(uint64_t now,uint64_t then)
{return now>=then && now-then<=2000000U;}
void gnss_time_decode_init(void){memset(states,0,sizeof(states));reference=0;}
void gnss_time_decode_bind(mcu_time_ref_t *r){reference=r;}
const gnss_time_decode_t *gnss_time_decode_latest(f9p_id_t id)
{return (id==F9P_A || id==F9P_B)?&states[id]:0;}
static void reject(f9p_id_t id,uint32_t reason)
{
  states[id].rejected++;states[id].support_valid=0;
  if(id==F9P_A && reference)mcu_time_ref_invalidate(reference,reason);
}
static int navigation_utc_cohort(const gnss_time_decode_t *s,uint64_t now)
{
  if(!s->gps_valid || !s->leap_offset_valid || !s->pvt_utc_valid ||
      s->pvt_tow_ms!=s->tow_ms || !fresh(now,s->gps_received_us) ||
      !fresh(now,s->pvt_received_us))return 0;
  int64_t delta=s->gps_tai_ns-(int64_t)(s->gps_minus_utc+19)*INT64_C(1000000000)-s->pvt_utc_ns;
  return delta>=-200000 && delta<=200000;
}
static int try_ls_resync(gnss_time_decode_t *s,uint64_t now)
{
  if(!s->ls_resync_pending)return 0;
  if(!fresh(now,s->ls_candidate_received_us)) {s->ls_resync_pending=0;return 0;}
  if(s->ls_reference_qualified || (s->ls_valid && s->ls_event_valid) ||
      !navigation_utc_cohort(s,now) || s->ls_candidate_tow_ms!=s->tow_ms ||
      s->ls_candidate_current_ls!=s->gps_minus_utc)return 0;
  /* A cold-start invalid iTOW never established an ordering reference. A
   * fresh, independently matched UTC epoch may replace it once. Keep the
   * candidate's original receive time; replays cannot renew its lifetime. */
  s->ls_seen=1;s->ls_tow_ms=s->ls_candidate_tow_ms;
  s->leap_received_us=s->ls_candidate_received_us;
  s->current_ls=s->ls_candidate_current_ls;s->leap_event_seconds=s->ls_candidate_event_seconds;
  s->ls_valid=1;s->ls_event_valid=1;s->leap_state=0;
  s->ls_reference_qualified=1;s->ls_resync_pending=0;
  s->ls_resync_count++;s->ls_raw_disposition=5;return 1;
}
static void accept_ls(gnss_time_decode_t *s,const uint8_t *p,uint64_t rx)
{
  s->ls_seen=1;s->ls_tow_ms=wire_v3_read_u32(p);
  s->leap_received_us=rx;s->current_ls=signed8(p[9]);s->leap_event_seconds=signed32(p+12);
  int32_t change=signed8(p[11]);s->ls_valid=p[4]==0 && (p[23]&1U) && !(p[23]&0xfcU);
  s->ls_event_valid=(p[23]&2U)!=0;s->leap_state=(change>=-1 && change<=1)?(int16_t)change:2;
  if(s->leap_state==2)s->ls_valid=0;
  s->ls_raw_disposition=1;
}
static void try_arm(f9p_id_t id,uint64_t now)
{
  gnss_time_decode_t *s=&states[id];const uint8_t *p=s->tp_payload;
  if(!s->have_tp || !s->gps_valid || !fresh(now,s->gps_received_us) ||
      now<s->tp_received_us || now-s->tp_received_us>980000U)return;
  int64_t tai;
  if(!mcu_time_ref_gps_tai(wire_v3_read_u16(p+12),wire_v3_read_u32(p),0,&tai))return;
  if(s->tp_bound && s->gps_sequence!=s->tp_bound_gps_sequence)return;
  int64_t delta=tai-s->gps_tai_ns;
  /* A navigation epoch may be any configured phase inside the preceding
   * second. The next integer PPS need not be exactly navigation+1s. */
  if(delta>1002000000)return;
  if(delta<=0) {s->have_tp=0;s->rejected++;return;}
  s->tp_bound=1;s->tp_bound_gps_sequence=s->gps_sequence;
  uint8_t utc=s->leap_offset_valid && s->ls_valid && s->ls_event_valid &&
    s->current_ls==s->gps_minus_utc && fresh(now,s->leap_received_us) &&
    s->pvt_utc_valid && s->pvt_tow_ms==s->tow_ms && fresh(now,s->pvt_received_us);
  int64_t utc_delta=s->gps_tai_ns-(int64_t)(s->gps_minus_utc+19)*1000000000-s->pvt_utc_ns;
  if(utc_delta < -200000 || utc_delta>200000)utc=0;
  if(s->leap_state && s->leap_event_seconds>=-3 && s->leap_event_seconds<=3)utc=0;
  if(id==F9P_A && reference)(void)mcu_time_ref_label_next(reference,now,tai,s->source_epoch,
    s->gps_sequence,s->tp_sequence,s->gps_minus_utc+19,utc,s->ls_valid?s->leap_state:2,
    signed32(p+8),(p[14]&0x10U)==0);
}
void gnss_time_decode_observe(f9p_id_t id,uint8_t cls,uint8_t msg,const uint8_t *p,uint16_t len,uint64_t rx,uint8_t rx_valid,uint32_t epoch)
{
  if(id!=F9P_A && id!=F9P_B)return;
  gnss_time_decode_t *s=&states[id];
  if((s->source_epoch && s->source_epoch!=epoch) || (cls==0xff && msg==0xff)) {
    memset(s,0,sizeof(*s));
    if(id==F9P_A && reference)mcu_time_ref_invalidate(reference,MCU_TIME_REASON_SOURCE_RESET);
  }
  s->source_epoch=epoch;
  if(!rx_valid || !p)return;
  if(cls==1 && msg==0x20 && len==16) {
    uint32_t tow=wire_v3_read_u32(p),acc=wire_v3_read_u32(p+12);
    int32_t frac=signed32(p+4),week=signed16(p+8);int64_t tai;
    if((p[11]&3U)!=3U || (p[11]&0xf8U) || week<0 || tow>=604800000U ||
        frac < -500000 || frac>500000 || !mcu_time_ref_gps_tai(week,tow,frac,&tai)) {
      s->gps_valid=0;reject(id,MCU_TIME_REASON_NO_LABEL);return;
    }
    if(s->gps_valid && tai<=s->gps_tai_ns) {
      if(tai==s->gps_tai_ns)s->duplicates++;else reject(id,MCU_TIME_REASON_TIME_JUMP);
      return;
    }
    s->tow_ms=tow;s->week=week;s->fraction_ns=frac;s->gps_tai_ns=tai;
    s->accuracy_ns=acc;s->gps_received_us=rx;s->gps_sequence++;s->gps_valid=1;
    s->leap_offset_valid=(p[11]&4U)!=0;s->gps_minus_utc=signed8(p[10]);
    if(s->gps_minus_utc < -64 || s->gps_minus_utc>64)s->leap_offset_valid=0;
  } else if(cls==1 && msg==7 && len==92) {
    s->pvt_tow_ms=wire_v3_read_u32(p);s->pvt_received_us=rx;
    /* UTC calendar cross-check is separate from GPS/TAI labeling. Avoid a
     * false UTC conversion at an unrepresentable positive leap second. */
    s->pvt_utc_valid=(p[11]&7U)==7U && calendar_ns(p,&s->pvt_utc_ns);
    if(!s->pvt_utc_valid)s->support_valid=0;
  } else if(cls==1 && msg==0x26 && len==24) {
    uint32_t ls_tow=wire_v3_read_u32(p);
    s->ls_raw_received_us=rx;s->ls_raw_tow_ms=ls_tow;s->ls_raw_count++;
    s->ls_raw_version=p[4];s->ls_raw_valid_flags=p[23];
    s->ls_raw_current_ls=p[9];s->ls_raw_change=p[11];s->ls_raw_disposition=0;
    if(ls_tow>=604800000U){s->support_valid=0;s->rejected++;s->ls_resync_pending=0;s->ls_raw_disposition=6;return;}
    if(p[4]!=0 || p[23]!=3 || signed8(p[11])!=0 ||
        (s->leap_offset_valid && signed8(p[9])!=s->gps_minus_utc))s->ls_resync_pending=0;
    if(s->ls_seen) {
      uint32_t advance=(ls_tow+604800000U-s->ls_tow_ms)%604800000U;
      if(!advance){s->duplicates++;s->ls_raw_disposition=2;return;}
      if(advance>=302400000U) {
        s->ls_raw_disposition=3;
        /* Only unqualified startup state can acquire a fresh LS epoch from
         * independently valid navigation UTC. Keep one candidate across
         * packet ordering; candidates must be new and at most the next GPS
         * second, with the original receive time and unchanged validity gate. */
        uint32_t ahead=(ls_tow+604800000U-s->tow_ms)%604800000U;
        uint32_t candidate_advance=(ls_tow+604800000U-s->ls_candidate_tow_ms)%604800000U;
        if(!s->ls_reference_qualified && (!s->ls_valid || !s->ls_event_valid) &&
            p[4]==0 && p[23]==3 && signed8(p[11])==0 &&
            s->gps_valid && s->leap_offset_valid && fresh(rx,s->gps_received_us) &&
            signed8(p[9])==s->gps_minus_utc && ahead<=1000U &&
            (!s->ls_candidate_seen || (candidate_advance && candidate_advance<302400000U))) {
          s->ls_candidate_tow_ms=ls_tow;s->ls_candidate_received_us=rx;
          s->ls_candidate_current_ls=signed8(p[9]);s->ls_candidate_event_seconds=signed32(p+12);
          s->ls_candidate_seen=1;s->ls_resync_pending=1;s->ls_raw_disposition=4;
        }
        if(!try_ls_resync(s,rx)) {
          s->duplicates++;
          if(s->ls_reference_qualified) {
            s->ls_valid=0;reject(id,MCU_TIME_REASON_TIME_JUMP);
          }
          return;
        }
      } else accept_ls(s,p,rx);
    } else accept_ls(s,p,rx);
    if(!s->ls_valid || !s->ls_event_valid || s->leap_state ||
        (s->leap_offset_valid && s->current_ls!=s->gps_minus_utc))s->support_valid=0;
  } else if(cls==0x0d && msg==1 && len==16) {
    uint32_t tow=wire_v3_read_u32(p);uint8_t flags=p[14],ref=p[15];
    if((flags&0x21U) || (flags&0xc0U) || (ref&15U)!=0 || tow>=604800000U || tow%1000 || wire_v3_read_u32(p+4)) {
      s->have_tp=0;reject(id,MCU_TIME_REASON_NO_LABEL);return;
    }
    /* TIM-TP qErrInvalid (bit4) qualifies only qErr, not integer time.
     * tpNotLocked (bit5) remains rejected above; total error stays unknown. */
    int64_t label,previous;
    if(!mcu_time_ref_gps_tai(wire_v3_read_u16(p+12),tow,0,&label)) {
      s->support_valid=0;s->rejected++;return;
    }
    if(s->tp_sequence && mcu_time_ref_gps_tai(wire_v3_read_u16(s->tp_payload+12),
        wire_v3_read_u32(s->tp_payload),0,&previous) && label<=previous) {
      s->duplicates++;return; /* No old-label receive-time or support renewal. */
    }
    memcpy(s->tp_payload,p,16);s->tp_bound=0;s->tp_sequence++;s->tp_received_us=rx;s->have_tp=1;
  }
  (void)try_ls_resync(s,rx);
  if(s->ls_seen && s->ls_valid && s->ls_event_valid && !s->leap_state &&
      s->ls_tow_ms==s->tow_ms && s->current_ls==s->gps_minus_utc &&
      fresh(rx,s->leap_received_us) && navigation_utc_cohort(s,rx))s->ls_reference_qualified=1;
  /* Do not revoke on a new TIMEGPS arriving before the matching PVT. Only a
   * complete cross-checked cohort extends the previous independent deadline. */
  if(!s->leap_offset_valid || (s->support_valid &&
      s->support_tai_minus_utc!=s->gps_minus_utc+19))s->support_valid=0;
  if(s->gps_valid && s->leap_offset_valid && s->pvt_utc_valid &&
      s->pvt_tow_ms==s->tow_ms && s->ls_valid && s->ls_event_valid &&
      !s->leap_state && s->current_ls==s->gps_minus_utc && s->have_tp &&
      fresh(rx,s->gps_received_us) &&
      fresh(rx,s->pvt_received_us) && fresh(rx,s->leap_received_us) && fresh(rx,s->tp_received_us)) {
    int64_t delta=s->gps_tai_ns-(int64_t)(s->gps_minus_utc+19)*INT64_C(1000000000)-s->pvt_utc_ns;
    if(delta>=-200000 && delta<=200000) {
      uint64_t oldest=s->gps_received_us;
      if(s->pvt_received_us<oldest)oldest=s->pvt_received_us;
      if(s->leap_received_us<oldest)oldest=s->leap_received_us;
      if(s->tp_received_us<oldest)oldest=s->tp_received_us;
      s->support_expires_us=oldest+2000000U;s->support_tai_minus_utc=s->gps_minus_utc+19;
      s->support_valid=1;
    } else s->support_valid=0;
  }
  try_arm(id,rx);
}
int gnss_time_decode_measurement(f9p_id_t id,uint32_t tow,uint64_t now,int64_t *tai)
{
  const gnss_time_decode_t *s=gnss_time_decode_latest(id);
  if(!s || !s->gps_valid || !fresh(now,s->gps_received_us) || tow!=s->tow_ms)return 0;
  if(tai)*tai=s->gps_tai_ns;
  return tai!=0;
}

int gnss_time_decode_support(f9p_id_t id,uint64_t now,mcu_time_ref_support_t *out)
{
  const gnss_time_decode_t *s=gnss_time_decode_latest(id);
  if(!out)return 0;
  memset(out,0,sizeof(*out));
  if(!s)return 0;
  out->source_epoch=s->source_epoch;out->tai_minus_utc_s=s->support_tai_minus_utc;
  out->leap_state=s->leap_state;out->expires_tick_us=s->support_expires_us;
  out->qualified=s->support_valid && now<s->support_expires_us;
  return out->qualified;
}
void gnss_time_decode_verify_label(uint64_t now){try_arm(F9P_A,now);}
