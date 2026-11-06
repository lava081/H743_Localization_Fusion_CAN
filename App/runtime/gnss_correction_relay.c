/* Wire authority: protocol/h743/v3/h743.proto (yinxicar-tree-support).
 * No HAL/heap/clock/network calls. Maximum complete RTCM 1029 bytes is one
 * persistent TX buffer, not a UART receive queue. CRC runs incrementally with
 * <=64 received bytes per invocation; only the final check is constant work. */
#include "gnss_correction_relay.h"
#include <limits.h>
#include <stdio.h>
#include <string.h>

enum { QUERY_UNIQUE=0, QUERY_MON=1, QUERY_CFG=2 };
static uint32_t u32(const uint8_t *p)
{ return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static int32_t i32(const uint8_t *p)
{ uint32_t x=u32(p);return x<=INT32_MAX?(int32_t)x:-1-(int32_t)(UINT32_MAX-x); }
static void put32(uint8_t *p,uint32_t x)
{ for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8U*i)); }
static int fresh(uint64_t now,uint64_t then,uint64_t limit)
{ return now>=then && now-then<=limit; }
static int same(const uint8_t *a,const uint8_t *b,size_t n)
{ return memcmp(a,b,n)==0; }
static int nonzero(const uint8_t *p,size_t n)
{ uint8_t x=0;for(size_t i=0;i<n;i++)x|=p[i];return x!=0; }
static void count(uint32_t *value)
{ if(*value<UINT32_MAX)(*value)++; }
static uint64_t after(uint64_t now,uint64_t duration)
{ return now>UINT64_MAX-duration?UINT64_MAX:now+duration; }
/* Exact allowlist: B/source1 GPIO route, receiver UART1, one RAM key.
 * No public arbitrary sender. Reply waits never own the physical TX buffer. */
#define RTCM_OBSERVE_KEY UINT32_C(0x20910269)
static int observation_identity(const gnss_correction_relay_t *r)
{
  const gnss_rtcm_observation_t *o=&r->rtcm_observation;
  const gnss_relay_receiver_t *s=&r->receiver[1];
  return s->seen && s->source_epoch==o->source_epoch;
}
static int observation_rover_ready(const gnss_correction_relay_t *r,uint64_t now)
{
  const gnss_relay_receiver_t *s=&r->receiver[1];
  return s->seen && s->proof_valid && fresh(now,s->verified_us,GNSS_RELAY_PROOF_TTL_US) &&
    s->receiver_uart==1 && s->baud==115200 && s->moving_rate==0 &&
    s->ubx_input && s->ubx_output;
}
static int observation_ready(const gnss_correction_relay_t *r,uint64_t now)
{ return observation_rover_ready(r,now) && r->status.target_ready && r->status.target_source==0; }
static void observation_fail(gnss_correction_relay_t *r,uint64_t now,uint8_t reason)
{
  gnss_rtcm_observation_t *o=&r->rtcm_observation;
  count(&o->failures);o->reason=reason;o->awaiting=0;
  if(o->may_be_enabled && !o->restore_attempted && observation_identity(r)) {
    o->state=GNSS_RTCM_OBS_DISABLE;o->restore_until_us=after(now,UINT64_C(6000000));
  } else {
    if(o->may_be_enabled)count(&o->restore_failures);
    o->state=GNSS_RTCM_OBS_FAILED;o->finished_us=now;
  }
}
void gnss_relay_rtcm_observation_arm(gnss_correction_relay_t *r)
{
  if(!r || r->rtcm_observation.state!=GNSS_RTCM_OBS_DISABLED)return;
  gnss_rtcm_observation_t *o=&r->rtcm_observation;
  static const uint16_t types[9]={1005,1033,1074,1084,1094,1114,1124,1230,4072};
  for(unsigned i=0;i<9;i++)o->slots[i].msg_type=types[i];
  o->state=GNSS_RTCM_OBS_ARMED;
}
static void observation_count(gnss_rtcm_observation_t *o,uint32_t *v)
{
  if(*v==UINT32_MAX)count(&o->counter_overflows);else (*v)++;
}
static void observation_rxm(gnss_correction_relay_t *r,const uint8_t *p,uint16_t n,uint64_t now)
{
  gnss_rtcm_observation_t *o=&r->rtcm_observation;
  if(!o->may_be_enabled || o->state>=GNSS_RTCM_OBS_DONE || !observation_identity(r))return;
  if(!o->started_us || now<o->started_us || now>=o->deadline_us)return; /* fixed receive window, no cleanup tail */
  if(n!=8 || p[0]!=2 || (p[1]&0xf8U)) {count(&o->malformed);return;}
  if(!o->total_received)o->first_received_us=now;
  o->last_received_us=now;observation_count(o,&o->total_received);
  if(p[1]&1U) {count(&o->crc_failed);return;} /* corrupt type/station not trusted */
  unsigned used=(p[1]>>1)&3U;
  if(used==3) {count(&o->malformed);return;}
  uint16_t sub=(uint16_t)((uint16_t)p[2]|(uint16_t)p[3]<<8);
  uint16_t station=(uint16_t)((uint16_t)p[4]|(uint16_t)p[5]<<8);
  uint16_t type=(uint16_t)((uint16_t)p[6]|(uint16_t)p[7]<<8);
  unsigned slot=0;for(;slot<9;slot++)if(o->slots[slot].msg_type==type && !sub)break;
  if(slot==9) {
    if(!o->other_count)o->other_first_received_us=now;
    o->other_last_received_us=now;observation_count(o,&o->other_count);
    observation_count(o,used==2?&o->other_used:used==1?&o->other_not_used:&o->other_unknown);
    o->other_msg_type=type;o->other_sub_type=sub;
    o->other_ref_station=station;return;
  }
  gnss_rtcm_observe_slot_t *v=&o->slots[slot];
  if(v->seen && v->ref_station!=station)observation_count(o,&v->station_changes);
  if(!v->seen) {v->first_received_us=now;v->first_ref_station=station;}
  v->ref_station=station;v->last_received_us=now;observation_count(o,&v->seen);
  observation_count(o,used==2?&v->used:used==1?&v->not_used:&v->unknown);
}
/* Called before ordinary discovery/audit association. Only our exact one-key
 * reply is consumed; unrelated frames continue to their existing owners. */
static int observation_reply(gnss_correction_relay_t *r,uint8_t cls,uint8_t id,
  const uint8_t *p,uint16_t n,uint64_t now)
{
  gnss_rtcm_observation_t *o=&r->rtcm_observation;
  if(!o->awaiting || !observation_identity(r))return 0;
  int setting=o->state==GNSS_RTCM_OBS_ENABLE || o->state==GNSS_RTCM_OBS_DISABLE;
  if(setting && cls==5 && (id==0 || id==1) && n==2 && p[0]==6 && p[1]==0x8a) {
    if(!fresh(now,o->sent_us,GNSS_RELAY_RESPONSE_US))return 1;
    o->awaiting=0;
    if(!id)observation_fail(r,now,GNSS_RTCM_OBS_REASON_NAK);
    else o->state=o->state==GNSS_RTCM_OBS_ENABLE?GNSS_RTCM_OBS_VERIFY_ON:GNSS_RTCM_OBS_VERIFY_OFF;
    return 1;
  }
  if(!setting && cls==6 && id==0x8b && n==9 && p[0]==1 && !p[1] && !p[2] && !p[3] && u32(p+4)==RTCM_OBSERVE_KEY) {
    if(!fresh(now,o->sent_us,GNSS_RELAY_RESPONSE_US))return 1;
    o->awaiting=0;
    if(o->state==GNSS_RTCM_OBS_BASELINE) {
      o->initial_value=p[8];
      if(p[8]>1U) {o->startup_nonzero_seen=1;observation_fail(r,now,GNSS_RTCM_OBS_REASON_READBACK);}
      else if(!p[8]) {o->baseline_verified=1;o->state=GNSS_RTCM_OBS_ARMED;o->ready_since_us=now;}
      else {o->startup_nonzero_seen=1;o->may_be_enabled=1;o->state=GNSS_RTCM_OBS_DISABLE;
        o->restore_until_us=after(now,UINT64_C(6000000));}
    } else if(p[8]!=(o->state==GNSS_RTCM_OBS_VERIFY_ON?1U:0U))observation_fail(r,now,GNSS_RTCM_OBS_REASON_READBACK);
    else if(o->state==GNSS_RTCM_OBS_VERIFY_ON)o->state=GNSS_RTCM_OBS_ACTIVE;
    else {
      o->may_be_enabled=0;
      if(!o->baseline_verified && !o->reason) {
        o->startup_recovered=1;o->baseline_verified=1;o->state=GNSS_RTCM_OBS_ARMED;o->ready_since_us=now;o->restore_attempted=0;
      } else {o->state=o->reason?GNSS_RTCM_OBS_FAILED:GNSS_RTCM_OBS_DONE;o->finished_us=now;}
    }
    return 1;
  }
  return 0;
}
static void observation_progress(gnss_correction_relay_t *r,uint64_t now)
{
  gnss_rtcm_observation_t *o=&r->rtcm_observation;
  if(o->state==GNSS_RTCM_OBS_DISABLED || o->state>=GNSS_RTCM_OBS_DONE)return;
  if(o->state==GNSS_RTCM_OBS_ARMED) {
    if(o->baseline_verified && !observation_identity(r)) {o->baseline_verified=0;o->ready_since_us=0;}
    if(!observation_ready(r,now))o->ready_since_us=0;
    else if(!o->baseline_verified) {
      o->source_epoch=r->receiver[1].source_epoch;memcpy(o->uid,r->receiver[1].uid,5);
      o->state=GNSS_RTCM_OBS_BASELINE;
    } else if(!o->ready_since_us)o->ready_since_us=now;
    else if(now>=o->ready_since_us && now-o->ready_since_us>=GNSS_RTCM_OBSERVE_DELAY_US) {
      o->source_epoch=r->receiver[1].source_epoch;memcpy(o->uid,r->receiver[1].uid,5);
      o->state=GNSS_RTCM_OBS_ENABLE;
    }
    return;
  }
  if(!observation_identity(r)) {observation_fail(r,now,GNSS_RTCM_OBS_REASON_IDENTITY);return;}
  if(o->may_be_enabled && o->started_us && o->state<GNSS_RTCM_OBS_DISABLE && now>=o->deadline_us) {
    o->state=GNSS_RTCM_OBS_DISABLE;o->awaiting=0;o->restore_until_us=after(now,UINT64_C(6000000));
  }
  if(o->awaiting && !fresh(now,o->sent_us,GNSS_RELAY_RESPONSE_US)) {
    observation_fail(r,now,GNSS_RTCM_OBS_REASON_TIMEOUT);return;
  }
  if(o->state>=GNSS_RTCM_OBS_DISABLE && now>=o->restore_until_us) {
    observation_fail(r,now,GNSS_RTCM_OBS_REASON_TIMEOUT);return;
  }
  if(o->may_be_enabled && o->state<GNSS_RTCM_OBS_DISABLE && !observation_ready(r,now))
    observation_fail(r,now,GNSS_RTCM_OBS_REASON_PROOF);
}
/* Low priority: no correction queued and no other UBX response pending. */
static int observation_send(gnss_correction_relay_t *r,uint64_t now)
{
  gnss_rtcm_observation_t *o=&r->rtcm_observation;
  if(o->state<GNSS_RTCM_OBS_BASELINE || o->state==GNSS_RTCM_OBS_ACTIVE ||
      o->state>=GNSS_RTCM_OBS_DONE || o->awaiting || !observation_identity(r) ||
      !(o->state>=GNSS_RTCM_OBS_DISABLE?observation_rover_ready(r,now):observation_ready(r,now)) ||
      r->status.state==GNSS_RELAY_QUEUED ||
      r->receiver[0].awaiting || r->receiver[1].awaiting ||
      r->receiver[0].audit_awaiting || r->receiver[1].audit_awaiting)return 0;
  uint8_t *p=o->tx;memset(p,0,sizeof(o->tx));
  int setting=o->state==GNSS_RTCM_OBS_ENABLE || o->state==GNSS_RTCM_OBS_DISABLE;
  size_t n=setting?17U:16U;p[0]=0xb5;p[1]=0x62;p[2]=6;p[3]=setting?0x8a:0x8b;p[4]=(uint8_t)(n-8U);
  if(setting) {p[7]=1;put32(p+10,RTCM_OBSERVE_KEY);p[14]=o->state==GNSS_RTCM_OBS_ENABLE?1U:0U;}
  else put32(p+10,RTCM_OBSERVE_KEY);
  uint8_t a=0,b=0;for(size_t i=2;i<n-2;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}p[n-2]=a;p[n-1]=b;
  r->tx_owner=GNSS_RELAY_TX_OBSERVE;r->tx_source=1;r->tx_result=0;r->tx_started_us=now;
  o->sent_us=now;o->awaiting=1;
  if(o->state==GNSS_RTCM_OBS_ENABLE) {
    for(unsigned i=0;i<9;i++) {uint16_t type=o->slots[i].msg_type;memset(&o->slots[i],0,sizeof(o->slots[i]));o->slots[i].msg_type=type;}
    o->crc_failed=o->malformed=o->counter_overflows=o->other_count=0;
    o->other_used=o->other_not_used=o->other_unknown=o->total_received=0;
    o->first_received_us=o->last_received_us=o->other_first_received_us=o->other_last_received_us=0;
    o->other_msg_type=o->other_sub_type=o->other_ref_station=0;
    o->may_be_enabled=1;o->started_us=now;o->deadline_us=after(now,GNSS_RTCM_OBSERVE_WINDOW_US);}
  if(o->state==GNSS_RTCM_OBS_DISABLE)o->restore_attempted=1;
  if(!r->send || !r->send(1,p,n,r->user)) {
    r->tx_owner=GNSS_RELAY_TX_NONE;observation_fail(r,now,GNSS_RTCM_OBS_REASON_TX);
  }
  return 1;
}

static void clear_slot(gnss_correction_relay_t *r)
{ r->used=r->total=r->last_offset=r->last_length=0;r->status.state=GNSS_RELAY_IDLE;
  r->status.next_offset=r->status.total_length=0; }
static int bump_epoch(gnss_correction_relay_t *r)
{
  if(r->status.target_epoch==UINT32_MAX) {
    r->epoch_exhausted=1;r->status.target_ready=0;r->status.reason=GNSS_RELAY_EPOCH;return 0;
  }
  r->status.target_epoch++;return 1;
}
void gnss_relay_close(gnss_correction_relay_t *r)
{
  if(!r)return;
  uint8_t was_open=r->open;
  if(was_open) {
    memcpy(r->retired_nonce,r->host_nonce,16);
    r->retired_target_epoch=r->session_target_epoch;
  }
  r->open=0;r->status.credit_bytes=0;
  if(was_open)(void)bump_epoch(r);
  if(r->status.state!=GNSS_RELAY_SENDING)clear_slot(r);
}
static void session_expire(gnss_correction_relay_t *r,uint64_t now)
{
  if(r->open && (!fresh(now,r->session_progress_us,GNSS_RELAY_SESSION_IDLE_US-1U))) {
    gnss_relay_close(r);count(&r->status.session_expired);r->status.reason=GNSS_RELAY_EXPIRED;
  }
}
static void target_refresh(gnss_correction_relay_t *r,uint64_t now)
{
  const unsigned target=GNSS_RELAY_MOVING_SOURCE,rover=GNSS_RELAY_ROVER_SOURCE;
  int ready=!r->epoch_exhausted;
  for(unsigned i=0;i<2;i++) {
    gnss_relay_receiver_t *s=&r->receiver[i];
    if(!s->proof_valid || !fresh(now,s->verified_us,GNSS_RELAY_PROOF_TTL_US))ready=0;
  }
  if(ready) {
    gnss_relay_receiver_t *s=&r->receiver[target],*v=&r->receiver[rover];
    ready=s->rtcm_input && s->ubx_input && s->ubx_output &&
      s->baud==115200U && s->moving_output && s->moving_rate>0 &&
      v->baud==115200U && v->ubx_input && v->ubx_output && v->moving_rate==0;
  }
  if(r->status.target_ready && (!ready || r->status.target_source!=target ||
      r->status.source_epoch!=r->receiver[target].source_epoch ||
      r->status.receiver_uart!=r->receiver[target].receiver_uart)) {
    r->status.target_ready=0;(void)bump_epoch(r);
    gnss_relay_close(r);r->status.reason=GNSS_RELAY_NOT_READY;
  }
  if(ready && !r->status.target_ready && !r->epoch_exhausted) {
    gnss_relay_receiver_t *s=&r->receiver[target];
    if(!bump_epoch(r)){gnss_relay_close(r);return;}
    r->status.target_ready=1;
    r->status.target_source=(uint8_t)target;r->status.receiver_uart=s->receiver_uart;
    r->status.source_epoch=s->source_epoch;memcpy(r->status.uid,s->uid,5);
    gnss_relay_close(r);
  }
  /* Report the current diagnostic UID without turning it into route authority. */
  if(ready)memcpy(r->status.uid,r->receiver[target].uid,5);
  if(ready)r->status.configuration_sequence=r->receiver[target].proof_sequence;
}
void gnss_relay_init(gnss_correction_relay_t *r,gnss_relay_send_fn send,void *user,
  uint64_t now)
{
  if(!r)return;
  memset(r,0,sizeof(*r));r->send=send;r->user=user;r->last_service_us=now;
  r->status.target_epoch=1;r->status.target_source=UINT8_MAX;
  r->status.reason=GNSS_RELAY_NOT_READY;
}
uint8_t gnss_relay_config_can_service(const gnss_correction_relay_t *r)
{
  if(!r)return 0;
  if(r->tx_owner!=GNSS_RELAY_TX_NONE && r->tx_owner!=GNSS_RELAY_TX_CONFIG)return 0;
  return !r->rtcm_observation.awaiting && !r->receiver[0].awaiting && !r->receiver[1].awaiting &&
    !r->receiver[0].audit_awaiting && !r->receiver[1].audit_awaiting;
}
int gnss_relay_send_config(gnss_correction_relay_t *r,const uint8_t *p,size_t n)
{
  if(!r || !p || !n || n>192U || !gnss_relay_config_can_service(r) ||
      r->tx_owner!=GNSS_RELAY_TX_NONE || !r->send)return 0;
  r->tx_owner=GNSS_RELAY_TX_CONFIG;r->tx_source=0;r->tx_result=0;
  if(!r->send(0,p,n,r->user)){r->tx_owner=GNSS_RELAY_TX_NONE;return 0;}
  return 1;
}
uint8_t gnss_relay_tx_complete(gnss_correction_relay_t *r,uint8_t source,uint8_t ok)
{
  if(!r || source!=r->tx_source || r->tx_owner==GNSS_RELAY_TX_NONE)return GNSS_RELAY_TX_NONE;
  uint8_t owner=r->tx_owner;
  /* CONFIG buffer belongs to the config module and completion is delivered
   * there by the integration callback. Relay-owned buffers wait for service. */
  if(owner==GNSS_RELAY_TX_CONFIG)r->tx_owner=GNSS_RELAY_TX_NONE;
  else if(!r->tx_result || !ok)r->tx_result=ok?1U:2U;
  return owner;
}
static uint16_t checksum(uint8_t *p,uint16_t n)
{
  uint8_t a=0,b=0;
  for(unsigned i=2;i<n;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}
  p[n++]=a;p[n++]=b;return n;
}
static void cfg_keys(uint8_t uart,uint32_t k[6])
{
  int two=uart==2;
  k[0]=two?0x40530001U:0x40520001U; /* receiver-side baud */
  k[1]=two?0x10750001U:0x10730001U; /* UBX input */
  k[2]=two?0x10750004U:0x10730004U; /* RTCM3 input */
  k[3]=two?0x10760001U:0x10740001U; /* UBX output */
  k[4]=0x10760004U; /* moving-base dedicated UART2 RTCM output */
  k[5]=0x20910300U; /* UART2 message 4072.0 rate */
}
static uint16_t query(gnss_correction_relay_t *r,gnss_relay_receiver_t *s)
{
  uint8_t *p=r->control;memset(p,0,GNSS_RELAY_CONTROL_BYTES);
  p[0]=0xb5;p[1]=0x62;
  if(s->stage==QUERY_UNIQUE){p[2]=0x27;p[3]=3;return checksum(p,6);}
  if(s->stage==QUERY_MON){p[2]=0x0a;p[3]=0x36;return checksum(p,6);}
  uint32_t keys[6];cfg_keys(s->receiver_uart,keys);
  p[2]=6;p[3]=0x8b;p[4]=28; /* version0, RAM layer0, position0 */
  for(unsigned i=0;i<6;i++)put32(p+10U+4U*i,keys[i]);
  return checksum(p,34);
}
static void discovery_fail(gnss_correction_relay_t *r,gnss_relay_receiver_t *s,uint64_t now)
{
  s->awaiting=0;s->proof_valid=0;s->stage=QUERY_UNIQUE;
  s->next_query_us=after(now,GNSS_RELAY_RECHECK_US);count(&s->rejected);count(&r->status.discovery_rejected);
  target_refresh(r,now);
}
static int cfg_read(gnss_relay_receiver_t *s,const uint8_t *p,uint16_t n)
{
  uint32_t keys[6],value[6]={0};uint8_t seen=0;unsigned pos=4;
  if(n<4 || p[0]!=1 || p[1]!=0 || p[2] || p[3])return 0;
  cfg_keys(s->receiver_uart,keys);
  while(pos<n) {
    if(n-pos<5)return 0;
    uint32_t key=u32(p+pos);pos+=4;unsigned i=0;
    for(;i<6;i++)if(keys[i]==key)break;
    if(i==6 || (seen&(1U<<i)))return 0;
    unsigned size=i?1:4;if(n-pos<size)return 0;
    value[i]=size==4?u32(p+pos):p[pos];pos+=size;seen|=(uint8_t)(1U<<i);
    if(i>0 && i<5 && value[i]>1)return 0;
  }
  if(seen!=63)return 0;
  s->baud=value[0];s->ubx_input=(uint8_t)value[1];s->rtcm_input=(uint8_t)value[2];
  s->ubx_output=(uint8_t)value[3];s->moving_output=(uint8_t)value[4];s->moving_rate=(uint8_t)value[5];
  return 1;
}
static uint64_t magnitude(int64_t x)
{ return x<0?(uint64_t)(-x):(uint64_t)x; }
static int date_valid(const uint8_t *p)
{
  unsigned year=(unsigned)p[4]|(unsigned)p[5]<<8,month=p[6],day=p[7];
  static const uint8_t days[12]={31,28,31,30,31,30,31,31,30,31,30,31};
  if(year<1980 || year>2200 || month<1 || month>12 || day<1)return 0;
  unsigned max=days[month-1];if(month==2 && year%4==0 && (year%100!=0 || year%400==0))max++;
  return day<=max;
}
static void pvt(gnss_relay_receiver_t *s,const uint8_t *p,uint16_t n,uint64_t now)
{
  if(n!=92){s->pvt_valid=0;return;}
  uint32_t tow=u32(p);int32_t lat=i32(p+28),lon=i32(p+24),nano=i32(p+16);
  uint8_t flags=p[21],carrier=flags>>6;
  int valid=tow<604800000U && (flags&1) && (p[20]==3 || p[20]==4) &&
    !(p[78]&1) && carrier!=3 && lat>=-900000000 && lat<=900000000 &&
    lon>=-1800000000 && lon<=1800000000 && u32(p+40)!=UINT32_MAX &&
    u32(p+44)!=UINT32_MAX && (p[11]&7)==7 && date_valid(p) &&
    p[8]<24 && p[9]<60 && p[10]<60 && nano>-1000000000 && nano<1000000000;
  /* Invalid same-epoch reports revoke immediately. Duplicate or out-of-order
   * positive reports never refresh the original receipt or revive a fix. */
  if(tow>=604800000U){s->pvt_valid=0;return;}
  if(s->pvt_seen) {
    uint32_t dt=(tow+604800000U-s->pvt_itow)%604800000U;
    if(!dt || dt>302400000U){if(!valid)s->pvt_valid=0;return;}
  }
  s->pvt_seen=1;s->pvt_itow=tow;s->pvt_valid=0;
  if(!valid)return;
  uint32_t alat=(uint32_t)magnitude(lat),alon=(uint32_t)magnitude(lon);
  uint32_t latmin=(alat%10000000U)*60U,lonmin=(alon%10000000U)*60U;
  int32_t centi=((int32_t)p[8]*3600+p[9]*60+p[10])*100+nano/10000000;
  if(nano<0 && nano%10000000)centi--;
  if(centi<0)centi+=8640000;
  if(centi>=8640000)centi-=8640000;
  unsigned sec=(unsigned)(centi/100),sub=(unsigned)(centi%100);
  unsigned quality=carrier==2?4U:carrier==1?5U:(flags&2)?2U:1U;
  int64_t alt=i32(p+36),geoid=(int64_t)i32(p+32)-alt;
  char body[GNSS_RELAY_GGA_BYTES];
  int len=snprintf(body,sizeof(body),
    "GPGGA,%02u%02u%02u.%02u,%02u%02u.%07u,%c,%03u%02u.%07u,%c,%u,%02u,,%s%lu.%03u,M,%s%lu.%03u,M,,",
    sec/3600,(sec/60)%60,sec%60,sub,(unsigned)(alat/10000000U),
    (unsigned)(latmin/10000000U),(unsigned)(latmin%10000000U),lat<0?'S':'N',
    (unsigned)(alon/10000000U),(unsigned)(lonmin/10000000U),(unsigned)(lonmin%10000000U),
    lon<0?'W':'E',quality,(unsigned)p[23],alt<0?"-":"",(unsigned long)(magnitude(alt)/1000U),
    (unsigned)(magnitude(alt)%1000U),geoid<0?"-":"",(unsigned long)(magnitude(geoid)/1000U),
    (unsigned)(magnitude(geoid)%1000U));
  if(len<0 || (size_t)len+6U>=sizeof(s->gga)){s->pvt_valid=0;return;}
  uint8_t sum=0;for(int i=0;i<len;i++)sum^=(uint8_t)body[i];
  int out=snprintf(s->gga,sizeof(s->gga),"$%s*%02X\r\n",body,(unsigned)sum);
  if(out<=0 || out>=(int)sizeof(s->gga)){s->pvt_valid=0;return;}
  s->gga_length=(uint8_t)out;s->pvt_itow=tow;s->pvt_received_us=now;s->pvt_seen=s->pvt_valid=1;
}
static void audit_finish(gnss_relay_receiver_t *s,uint64_t now)
{
  s->audit_awaiting=0;
  s->audit_group=(uint8_t)((s->audit_group+1U)%GNSS_AUDIT_GROUPS);
  s->audit_next_us=after(now,s->audit_group?UINT64_C(500000):UINT64_C(5000000));
}
void gnss_relay_observe(gnss_correction_relay_t *r,uint8_t source,uint8_t cls,uint8_t id,
  const uint8_t *p,uint16_t n,uint64_t now,uint8_t time_valid,uint32_t epoch)
{
  if(!r || source>1)return;
  session_expire(r,now);
  gnss_relay_receiver_t *s=&r->receiver[source];
  if(!s->seen || s->source_epoch!=epoch || (cls==0xff && id==0xff)) {
    /* Preserve HAL buffer ownership: this reset touches source evidence only. */
    uint32_t sequence=s->proof_sequence;memset(s,0,sizeof(*s));s->proof_sequence=sequence;
    s->seen=1;s->source_epoch=epoch;s->quiet_until_us=after(now,GNSS_RELAY_SOURCE_QUIET_US);
    s->next_query_us=s->quiet_until_us;target_refresh(r,now);
  }
  if(!time_valid || (!p && n))return;
  if(source==1 && cls==2 && id==0x32){observation_rxm(r,p,n,now);return;}
  if(source==1 && observation_reply(r,cls,id,p,n,now))return;
  /* A timed-out exact diagnostic VALGET may arrive during a later ready CFG
   * query. Never reinterpret it as contradictory identity/proof evidence. */
  if(source==1 && cls==6 && id==0x8b && n==9 && p[0]==1 &&
      !p[1] && !p[2] && !p[3] && u32(p+4)==RTCM_OBSERVE_KEY)return;
  if(cls==1 && id==7){pvt(s,p,n,now);return;}
  if(s->audit_awaiting && cls==6 && id==0x8b) {
    if(fresh(now,s->audit_query_us,GNSS_RELAY_RESPONSE_US) &&
        gnss_audit_response(s->audit_group,p,n,s->audit_values[s->audit_group])) {
      s->audit_status[s->audit_group]=GNSS_AUDIT_READBACK;
      s->audit_valid|=(uint8_t)(1U<<s->audit_group);
      s->audit_received_us[s->audit_group]=now;
    } else {
      s->audit_status[s->audit_group]=GNSS_AUDIT_MALFORMED;
      count(&s->audit_rejected);
    }
    audit_finish(s,now);return;
  }
  if(!s->awaiting)return;
  int expected=(s->stage==QUERY_UNIQUE && cls==0x27 && id==3) ||
    (s->stage==QUERY_MON && cls==0x0a && id==0x36) ||
    (s->stage==QUERY_CFG && cls==6 && id==0x8b);
  if(!expected)return;
  if(!fresh(now,s->query_us,GNSS_RELAY_RESPONSE_US) && s->stage!=QUERY_UNIQUE) {
    discovery_fail(r,s,now);return;
  }
  if(s->stage==QUERY_UNIQUE) {
    /* Optional diagnostics: absent/malformed/zero/replaced IDs never gate the
     * GPIO role or refresh/revoke the independent MON/CFG proof. */
    if(fresh(now,s->query_us,GNSS_RELAY_RESPONSE_US) &&
        n==9 && p[0]==1 && !p[1] && !p[2] && !p[3]) {
      memcpy(s->uid,p+4,5);memcpy(s->raw_unique,p,n);s->raw_unique_length=n;
    } else {
      memset(s->uid,0,5);s->raw_unique_length=0;
    }
  } else if(s->stage==QUERY_MON) {
    uint8_t ports=n>=8?p[1]:0,output=n>=8?(uint8_t)((p[2]>>2)&7):0;
    if(n<8 || p[0]!=0 || !ports || ports>8 || n!=8U+40U*ports ||
        p[3] || (p[2]&0xe3U) || (output!=0 && output!=2)) {discovery_fail(r,s,now);return;}
    /* Both board host connectors are wired to receiver UART1. HPG1.32 has
     * no documented outputPort bits; its zero is not an unsupported port.
     * Require UART1 in the MON table and exact UART1 CFG readback next.
     * A newer explicit UART2 output indication contradicts this wiring. */
    uint8_t uart1_seen=0;
    for(unsigned i=0;i<ports;i++) {
      const uint8_t *group=p+8U+40U*i;
      if(group[0]==0 && group[1]==1)uart1_seen=1;
      for(unsigned j=28;j<36;j++)if(group[j]) {discovery_fail(r,s,now);return;}
      for(unsigned j=0;j<i;j++)if(!memcmp(group,p+8U+40U*j,2)) {
        discovery_fail(r,s,now);return;
      }
    }
    if(!uart1_seen) {discovery_fail(r,s,now);return;}
    uint8_t uart=1;
    if(s->proof_valid && s->receiver_uart!=uart)s->proof_valid=0;
    s->receiver_uart=uart;memcpy(s->raw_mon,p,n);s->raw_mon_length=n;
  } else {
    if(n>sizeof(s->raw_cfg) || !cfg_read(s,p,n)) {
      /* A late optional audit VALGET has no UBX transaction ID. An exact
       * diagnostic keyset must not revoke/renew the independent ready proof. */
      uint32_t ignored[GNSS_AUDIT_KEYS];
      for(uint8_t group=0;group<GNSS_AUDIT_GROUPS;group++)
        if(gnss_audit_response(group,p,n,ignored))return;
      discovery_fail(r,s,now);return;
    }
    memcpy(s->raw_cfg,p,n);s->raw_cfg_length=n;
    if(s->proof_sequence==UINT32_MAX){discovery_fail(r,s,now);return;}
    if(!s->proof_valid)s->audit_next_us=after(now,UINT64_C(500000));
    s->proof_valid=1;s->verified_us=now;s->proof_sequence++;s->stage=QUERY_UNIQUE;
    s->next_query_us=after(now,GNSS_RELAY_RECHECK_US);s->awaiting=0;target_refresh(r,now);return;
  }
  s->stage++;s->awaiting=0;s->next_query_us=now;target_refresh(r,now);
}
static void expire_slot(gnss_correction_relay_t *r,uint64_t now)
{
  if((r->status.state==GNSS_RELAY_ASSEMBLING || r->status.state==GNSS_RELAY_QUEUED) &&
      now>=r->deadline_us) {
    clear_slot(r);count(&r->status.expired);r->status.reason=GNSS_RELAY_EXPIRED;
  }
}
void gnss_relay_service(gnss_correction_relay_t *r,uint64_t now,uint8_t config_busy)
{
  if(!r)return;
  if(now<r->last_service_us) {
    if(r->rtcm_observation.state>GNSS_RTCM_OBS_ARMED && r->rtcm_observation.state<GNSS_RTCM_OBS_DONE)
      observation_fail(r,now,GNSS_RTCM_OBS_REASON_CLOCK);
    gnss_relay_close(r);r->status.reason=GNSS_RELAY_CLOCK;
    for(unsigned i=0;i<2;i++)r->receiver[i].proof_valid=0;
    target_refresh(r,now);return;
  }
  r->last_service_us=now;
  /* Expire before processing a late TC: a physical completion must not revive
   * a session whose lease elapsed while the main loop was unavailable. */
  session_expire(r,now);
  if(r->tx_result) {
    uint8_t result=r->tx_result,owner=r->tx_owner,source=r->tx_source;
    r->tx_result=0;r->tx_owner=GNSS_RELAY_TX_NONE;
    if(owner==GNSS_RELAY_TX_RTCM) {
      if(result==1 && !r->stalled) {
        count(&r->status.tx_completed);r->status.completed_frame_id=r->status.frame_id;
        r->status.reason=GNSS_RELAY_OK;r->status.state=GNSS_RELAY_COMPLETE;
        if(r->open && r->status.frame_target_epoch==r->status.target_epoch &&
            r->status.frame_source_epoch==r->status.source_epoch &&
            same(r->status.frame_nonce,r->host_nonce,16))r->session_progress_us=now;
        /* Keep immutable final-fragment/TC evidence until next frame. Lost
         * ACK retries receive COMPLETE; they cannot cause another UART TX. */
      } else {
        if(!r->stalled)count(&r->status.tx_failed);
        gnss_relay_close(r);r->status.reason=GNSS_RELAY_TX_ERROR;clear_slot(r);
      }
    } else if(owner==GNSS_RELAY_TX_OBSERVE && (result!=1 || r->stalled)) {
      observation_fail(r,now,GNSS_RTCM_OBS_REASON_TX);
    } else if(owner==GNSS_RELAY_TX_DISCOVERY && (result!=1 || r->stalled)) {
      if(r->tx_audit) {
        gnss_relay_receiver_t *v=&r->receiver[source];
        if(v->audit_awaiting && v->audit_query_us==r->tx_started_us) {
          v->audit_status[v->audit_group]=GNSS_AUDIT_TX_ERROR;
          count(&v->audit_rejected);audit_finish(v,now);
        }
      } else discovery_fail(r,&r->receiver[source],now);
    }
    r->tx_audit=0;r->stalled=0;
  }
  uint64_t tx_limit=r->tx_owner==GNSS_RELAY_TX_RTCM?GNSS_RELAY_TX_US:GNSS_RELAY_CONTROL_TX_US;
  if((r->tx_owner==GNSS_RELAY_TX_RTCM || r->tx_owner==GNSS_RELAY_TX_DISCOVERY || r->tx_owner==GNSS_RELAY_TX_OBSERVE) &&
      !r->stalled && !fresh(now,r->tx_started_us,tx_limit)) {
    r->stalled=1;count(&r->status.tx_failed);
    if(r->tx_owner==GNSS_RELAY_TX_OBSERVE) {
      observation_fail(r,now,GNSS_RTCM_OBS_REASON_TX);
    } else if(!r->tx_audit) {
      gnss_relay_close(r);r->status.reason=GNSS_RELAY_TX_STALLED;
      if(r->tx_owner==GNSS_RELAY_TX_DISCOVERY)r->receiver[r->tx_source].proof_valid=0;
    }
  }
  for(unsigned i=0;i<2;i++) {
    gnss_relay_receiver_t *s=&r->receiver[i];
    if(s->audit_awaiting && !fresh(now,s->audit_query_us,GNSS_RELAY_RESPONSE_US)) {
      s->audit_status[s->audit_group]=GNSS_AUDIT_TIMEOUT;
      count(&s->audit_timeouts);audit_finish(s,now);
    }
    if(s->awaiting && !fresh(now,s->query_us,GNSS_RELAY_RESPONSE_US)) {
      /* Missing a read-only poll reply is not contradictory identity/config
       * evidence. Keep only the ORIGINAL proof and timestamp, never renew it.
       * An unavailable receiver still loses qualification at the unchanged
       * 6s TTL; malformed replies, stream changes and TX faults revoke now.
       * Start audits at 3s, leaving room inside that TTL for a bounded retry.
       * No loop or extra TX is performed here. */
      count(&s->timeouts);count(&s->rejected);count(&r->status.discovery_rejected);
      s->last_timeout_stage=s->stage;s->last_timeout_us=now;
      /* A missing SEC-UNIQID response is optional; still prove MON/CFG. */
      if(s->stage==QUERY_UNIQUE) {
        memset(s->uid,0,5);s->raw_unique_length=0;s->stage=QUERY_MON;
      } else s->stage=QUERY_UNIQUE;
      s->awaiting=0;
      s->next_query_us=after(now,GNSS_RELAY_RETRY_US);
    }
  }
  target_refresh(r,now);expire_slot(r,now);
  observation_progress(r,now);
  if(config_busy || r->tx_owner!=GNSS_RELAY_TX_NONE || r->stalled)return;
  /* At most one query or one RTCM frame may start per invocation. */
  /* A completed read-only poll may await its RX response while an independent
   * RTCM frame uses TX. Keep one UBX query and one physical TX at a time. */
  for(unsigned n=0;n<2 && !r->rtcm_observation.awaiting && !r->receiver[0].awaiting && !r->receiver[1].awaiting &&
      !r->receiver[0].audit_awaiting && !r->receiver[1].audit_awaiting;n++) {
    unsigned i=(r->discovery_source+n)%2;gnss_relay_receiver_t *s=&r->receiver[i];
    if(!s->seen || now<s->next_query_us)continue;
    uint16_t len=query(r,s);r->tx_owner=GNSS_RELAY_TX_DISCOVERY;r->tx_source=(uint8_t)i;
    r->tx_result=0;r->tx_started_us=now;s->query_us=now;s->awaiting=1;
    if(!r->send || !r->send((uint8_t)i,r->control,len,r->user)) {
      r->tx_owner=GNSS_RELAY_TX_NONE;discovery_fail(r,s,now);
    } else count(&r->status.discovery_queries);
    r->discovery_source=(uint8_t)((i+1U)%2);return;
  }
  /* One bounded optional audit, only when no correction is queued. Awaiting
   * its RX never holds TX, and diagnostic failure never changes proof/lease. */
  for(unsigned n=0;n<2 && !r->rtcm_observation.awaiting && r->status.state!=GNSS_RELAY_QUEUED &&
      !r->receiver[0].awaiting && !r->receiver[1].awaiting &&
      !r->receiver[0].audit_awaiting && !r->receiver[1].audit_awaiting;n++) {
    unsigned i=(r->audit_source+n)%2;gnss_relay_receiver_t *s=&r->receiver[i];
    if(!s->proof_valid || now<s->audit_next_us)continue;
    /* Receiver UART2's link group is exactly the existing ready CFG keyset.
     * Reuse its ORIGINAL readback timestamp; an extra indistinguishable UBX
     * query could later be misattributed as ready proof after audit timeout. */
    if(!s->audit_group && s->receiver_uart==2U &&
        gnss_audit_response(0,s->raw_cfg,s->raw_cfg_length,s->audit_values[0])) {
      s->audit_valid|=1U;s->audit_status[0]=GNSS_AUDIT_READBACK;
      s->audit_received_us[0]=s->verified_us;audit_finish(s,now);
      r->audit_source=(uint8_t)((i+1U)%2);return;
    }
    size_t len=gnss_audit_query(s->audit_group,r->control,sizeof(r->control));
    if(!len)continue;
    s->audit_valid&=(uint8_t)~(1U<<s->audit_group);
    s->audit_status[s->audit_group]=GNSS_AUDIT_WAITING;
    s->audit_query_us=now;s->audit_awaiting=1;
    r->tx_owner=GNSS_RELAY_TX_DISCOVERY;r->tx_source=(uint8_t)i;
    r->tx_audit=1;r->tx_result=0;r->tx_started_us=now;
    if(!r->send || !r->send((uint8_t)i,r->control,len,r->user)) {
      r->tx_owner=GNSS_RELAY_TX_NONE;r->tx_audit=0;
      s->audit_status[s->audit_group]=GNSS_AUDIT_TX_ERROR;
      count(&s->audit_rejected);audit_finish(s,now);
    }
    r->audit_source=(uint8_t)((i+1U)%2);return;
  }
  if(observation_send(r,now))return;
  if(r->status.state==GNSS_RELAY_QUEUED && r->status.target_ready && r->open) {
    uint64_t wire_us=((uint64_t)r->total*10000000U+115199U)/115200U;
    /* Software local-age bound includes all on-wire bytes. The final physical
     * TC may run later under IRQ load; measured WCET/line evidence is separate. */
    if(now>=r->deadline_us || wire_us>=r->deadline_us-now) {
      clear_slot(r);count(&r->status.expired);r->status.reason=GNSS_RELAY_EXPIRED;return;
    }
    r->tx_owner=GNSS_RELAY_TX_RTCM;r->tx_source=r->status.target_source;
    r->tx_result=0;r->tx_started_us=now;r->status.state=GNSS_RELAY_SENDING;
    if(!r->send || !r->send(r->tx_source,r->frame,r->total,r->user)) {
      r->tx_owner=GNSS_RELAY_TX_NONE;clear_slot(r);count(&r->status.tx_failed);
      gnss_relay_close(r);r->status.reason=GNSS_RELAY_TX_ERROR;
    } else count(&r->status.tx_started);
  }
}
int gnss_relay_open(gnss_correction_relay_t *r,const uint8_t nonce[16],
  const uint8_t expected[5],uint32_t expected_epoch,uint64_t now)
{
  if(!r || !nonce || !expected || !nonzero(nonce,16))return GNSS_RELAY_SESSION;
  session_expire(r,now);
  target_refresh(r,now);expire_slot(r,now);
  if(r->epoch_exhausted || expected_epoch!=r->status.target_epoch)return GNSS_RELAY_EPOCH;
  if(!r->status.target_ready)return GNSS_RELAY_NOT_READY;
  if(r->open)return same(nonce,r->host_nonce,16)?GNSS_RELAY_OK:GNSS_RELAY_BUSY;
  if(r->status.state==GNSS_RELAY_SENDING || r->stalled)return GNSS_RELAY_BUSY;
  /* A closed session nonce is retired. Replaying OPEN must not reset the
   * consumed frame watermark. New IPC/stream/MCU context needs a new nonce. */
  if(nonzero(r->host_nonce,16) && same(nonce,r->host_nonce,16))return GNSS_RELAY_SESSION;
  gnss_relay_close(r);memcpy(r->host_nonce,nonce,16);
  r->have_frame_id=0;r->last_heartbeat_id=0;r->session_target_epoch=expected_epoch;
  r->open=1;r->session_progress_us=now;
  r->status.reason=GNSS_RELAY_OK;return GNSS_RELAY_OK;
}
int gnss_relay_keepalive(gnss_correction_relay_t *r,const uint8_t nonce[16],
  const uint8_t expected[5],uint32_t epoch,uint32_t id,uint64_t now)
{
  if(!r || !nonce || !expected || !id)return GNSS_RELAY_SESSION;
  if(now<r->session_progress_us)return GNSS_RELAY_CLOCK;
  session_expire(r,now);target_refresh(r,now);
  if(!r->open || !same(nonce,r->host_nonce,16))return GNSS_RELAY_SESSION;
  if(epoch!=r->status.target_epoch)return GNSS_RELAY_EPOCH;
  if(!r->status.target_ready)return GNSS_RELAY_NOT_READY;
  if(id<r->last_heartbeat_id)return GNSS_RELAY_ORDER;
  if(id>r->last_heartbeat_id) {
    r->last_heartbeat_id=id;r->session_progress_us=now;
  }
  return GNSS_RELAY_OK;
}
int gnss_relay_fragment(gnss_correction_relay_t *r,const uint8_t nonce[16],
  uint32_t epoch,uint32_t id,uint16_t offset,uint16_t total,const uint8_t *p,uint8_t n,
  uint16_t ttl_ms,uint64_t now)
{
  if(!r)return GNSS_RELAY_SESSION;
  session_expire(r,now);
  target_refresh(r,now);expire_slot(r,now);
  if(!r->open || !nonce || !same(nonce,r->host_nonce,16)) {
    count(&r->status.session_rejected);return GNSS_RELAY_SESSION;
  }
  if(!r->status.target_ready)return GNSS_RELAY_NOT_READY;
  if(epoch!=r->status.target_epoch){count(&r->status.epoch_rejected);return GNSS_RELAY_EPOCH;}
  if(!p || !n || n>GNSS_RELAY_FRAGMENT_BYTES || total<6 || total>GNSS_RELAY_FRAME_BYTES ||
      offset>total || n>total-offset || !ttl_ms || ttl_ms>1000) {
    count(&r->status.rejected);return GNSS_RELAY_LENGTH;
  }
  if(r->status.state!=GNSS_RELAY_IDLE && id==r->status.frame_id && total==r->total &&
      offset==r->last_offset && n==r->last_length && same(p,r->frame+offset,n)) {
    count(&r->status.duplicates);return GNSS_RELAY_DUPLICATE;
  }
  if(r->status.state==GNSS_RELAY_SENDING || r->status.state==GNSS_RELAY_QUEUED) {
    count(&r->status.rejected);return GNSS_RELAY_BUSY;
  }
  if(r->status.state==GNSS_RELAY_IDLE || r->status.state==GNSS_RELAY_COMPLETE) {
    if(offset || (r->have_frame_id && id<=r->last_frame_id)) {
      count(&r->status.rejected);return GNSS_RELAY_ORDER;
    }
    r->last_frame_id=id;r->have_frame_id=1;r->status.frame_id=id;
    r->status.frame_target_epoch=r->status.target_epoch;
    r->status.frame_source_epoch=r->status.source_epoch;
    r->status.frame_source=r->status.target_source;memcpy(r->status.frame_nonce,r->host_nonce,16);
    r->total=total;r->used=0;r->crc=0;r->deadline_us=after(now,(uint64_t)ttl_ms*1000U);
    r->status.state=GNSS_RELAY_ASSEMBLING;r->status.total_length=total;
  }
  if(id!=r->status.frame_id || total!=r->total) {count(&r->status.rejected);return GNSS_RELAY_ORDER;}
  if(offset!=r->used) {
    count(&r->status.rejected);return GNSS_RELAY_ORDER;
  }
  uint64_t supplied=after(now,(uint64_t)ttl_ms*1000U);
  if(supplied<r->deadline_us)r->deadline_us=supplied; /* never extend first receipt */
  memcpy(r->frame+offset,p,n);r->last_offset=offset;r->last_length=n;
  for(unsigned i=0;i<n && (unsigned)offset+i<r->total-3U;i++) {
    r->crc^=(uint32_t)p[i]<<16;
    for(unsigned bit=0;bit<8;bit++)
      r->crc=(r->crc<<1)^((r->crc&0x800000U)?0x1864cfbU:0);
    r->crc&=0xffffffU;
  }
  r->used=(uint16_t)(r->used+n);r->status.next_offset=r->used;count(&r->status.fragments);
  if(r->used==r->total) {
    if(r->frame[0]!=0xd3 || (r->frame[1]&0xfc) ||
        6U+((unsigned)(r->frame[1]&3)<<8)+r->frame[2]!=r->total) {
      clear_slot(r);count(&r->status.crc_errors);r->status.reason=GNSS_RELAY_CRC;return GNSS_RELAY_CRC;
    }
    uint32_t got=(uint32_t)r->frame[r->total-3U]<<16|(uint32_t)r->frame[r->total-2U]<<8|r->frame[r->total-1U];
    if(r->crc!=got){clear_slot(r);count(&r->status.crc_errors);r->status.reason=GNSS_RELAY_CRC;return GNSS_RELAY_CRC;}
    r->status.state=GNSS_RELAY_QUEUED;
  }
  r->session_progress_us=now;r->status.reason=GNSS_RELAY_OK;return GNSS_RELAY_OK;
}
gnss_relay_status_t gnss_relay_status(gnss_correction_relay_t *r,uint64_t now)
{
  gnss_relay_status_t zero={0};if(!r)return zero;
  session_expire(r,now);
  target_refresh(r,now);expire_slot(r,now);
  r->status.credit_bytes=(uint8_t)(r->open && r->status.target_ready &&
    (r->status.state==GNSS_RELAY_IDLE || r->status.state==GNSS_RELAY_ASSEMBLING ||
     r->status.state==GNSS_RELAY_COMPLETE)?GNSS_RELAY_FRAGMENT_BYTES:0);
  return r->status;
}
int gnss_relay_gga(gnss_correction_relay_t *r,uint64_t now,char *out,size_t cap,uint32_t *tow,uint64_t *receipt)
{
  if(!r || !out)return 0;
  session_expire(r,now);
  target_refresh(r,now);
  if(!r->status.target_ready)return 0;
  gnss_relay_receiver_t *s=&r->receiver[r->status.target_source];
  if(!s->pvt_valid || !fresh(now,s->pvt_received_us,1500000U) || cap<=s->gga_length)return 0;
  memcpy(out,s->gga,(size_t)s->gga_length+1U);
  if(tow)*tow=s->pvt_itow;
  if(receipt)*receipt=s->pvt_received_us;
  return s->gga_length;
}
