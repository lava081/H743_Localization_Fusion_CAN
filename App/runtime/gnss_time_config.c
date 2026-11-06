#include "gnss_time_config.h"
#include <limits.h>
#include <string.h>

enum { ACTION_GET=1,ACTION_SET=2,ACTION_MON=3,ACTION_TP5=4,
  WAIT_GET=1,WAIT_ACK=2,WAIT_MON=3,WAIT_TP5=4 };
static uint32_t u32(const uint8_t *p)
{ return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static void put32(uint8_t *p,uint32_t x)
{ for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8U*i)); }
static int age_ok(uint64_t now,uint64_t then,uint64_t limit)
{ return now>=then && now-then<=limit; }
static void phase_revoke(gnss_time_config_t *c,uint8_t reason)
{ c->status.phase.valid=0;c->status.phase.reason=reason; }
static void fault(gnss_time_config_t *c,uint8_t reason)
{
  c->status.state=GNSS_CONFIG_FAULT;c->status.reason=reason;
  c->status.ram_verified=0;c->status.integer_contract_verified=0;
  c->status.required_messages_observed=0;c->awaiting=0;c->pending_action=0;
  c->contract_evidence_id=0;c->restart_discovery=0;
  phase_revoke(c,GNSS_CONFIG_PHASE_CONFIG_FAULT);
}
static void add(gnss_time_config_t *c,uint32_t key,uint8_t size,uint32_t desired,uint8_t writable)
{
  if(c->key_count>=GNSS_CONFIG_MAX_KEYS)return;
  gnss_config_key_t *k=&c->keys[c->key_count++];
  k->key=key;k->size=size;k->value=0;k->desired=desired;k->writable=writable;
}
static void keys(gnss_time_config_t *c)
{
  c->key_count=0;
  add(c,0x20050023U,1,0,1); /* pulse definition: period */
  add(c,0x20050030U,1,1,1); /* pulse length definition: length */
  add(c,0x40050002U,4,1000000U,1);
  add(c,0x40050003U,4,1000000U,1);
  add(c,0x40050004U,4,100000U,1);
  add(c,0x40050005U,4,100000U,1);
  add(c,0x10050007U,1,1,1); /* enabled */
  add(c,0x10050008U,1,1,1); /* GNSS synchronous */
  add(c,0x10050009U,1,1,1); /* locked parameters */
  add(c,0x1005000aU,1,1,1); /* integer TOW */
  add(c,0x1005000bU,1,1,1); /* rising edge */
  add(c,0x2005000cU,1,1,1); /* GPS grid */
  add(c,0x30210001U,2,0,0); /* measurement period: READ ONLY */
  add(c,0x30210002U,2,0,0); /* nav ratio: READ ONLY */
  add(c,0x30050001U,2,0,0); /* calibrated antenna delay: READ ONLY */
  add(c,0x40050006U,4,0,0); /* calibrated user delay: READ ONLY */
  if(c->status.port_verified) {
    uint8_t two=c->status.receiver_uart==2;
    add(c,two?0x20910049U:0x20910048U,1,1,1); /* TIMEGPS */
    add(c,two?0x20910062U:0x20910061U,1,1,1); /* TIMELS */
    add(c,two?0x2091017fU:0x2091017eU,1,1,1); /* TIM-TP */
    add(c,two?0x40530001U:0x40520001U,4,0,0); /* baud */
    add(c,two?0x10750001U:0x10730001U,1,0,0); /* UBX in */
    add(c,two?0x10760001U:0x10740001U,1,0,0); /* UBX out */
  }
}
void gnss_time_config_init(gnss_time_config_t *c,gnss_config_send_fn send,void *user,uint64_t now)
{
  if(!c)return;
  memset(c,0,sizeof(*c));c->send=send;c->user=user;
  c->status.state=GNSS_CONFIG_OBSERVING;c->last_service_us=now;
  c->next_action_us=now;c->pending_action=ACTION_MON;keys(c);
}
static void select_port(gnss_time_config_t *c,uint8_t uart,uint32_t evidence,
  uint8_t kind,uint64_t now)
{
  c->status.receiver_uart=uart;c->status.port_verified=1;c->status.port_evidence_id=evidence;
  c->status.port_evidence_kind=kind;c->status.port_observed_us=now;
  c->status.state=GNSS_CONFIG_READING;c->status.reason=GNSS_CONFIG_REASON_NONE;
  c->status.ram_verified=0;c->status.required_messages_observed=0;
  c->status.configuration_confirmed_us=0;
  c->status.configuration_epoch++;c->contract_evidence_id=0;
  phase_revoke(c,GNSS_CONFIG_PHASE_CONTEXT);
  c->have_phase_snapshot=0;
  c->awaiting=0;c->pending_action=ACTION_GET;c->next_action_us=now;
  c->monitor_only=0;c->restart_discovery=0;keys(c);
}
int gnss_time_config_set_port(gnss_time_config_t *c,uint8_t uart,uint32_t evidence,uint64_t now)
{
  if(!c || (uart!=1 && uart!=2) || !evidence || c->tx_active ||
      now<c->last_service_us || c->awaiting)return 0;
  /* Do not reuse old untagged UBX ACKs after a timed out transaction. */
  if(c->status.state==GNSS_CONFIG_FAULT &&
      (now<c->sent_us || now-c->sent_us<=2000000U))return 0;
  select_port(c,uart,evidence,GNSS_CONFIG_PORT_EXTERNAL,now);return 1;
}
static uint16_t build(gnss_time_config_t *c,uint8_t action)
{
  uint8_t *p=c->tx;size_t pos=10;
  if(action==ACTION_MON) {
    static const uint8_t poll[8]={0xb5,0x62,0x0a,0x36,0,0,0x40,0xca};
    memcpy(p,poll,sizeof(poll));return sizeof(poll);
  }
  if(action==ACTION_TP5) {
    static const uint8_t poll[9]={0xb5,0x62,0x06,0x31,1,0,0,0x38,0xe5};
    memcpy(p,poll,sizeof(poll));return sizeof(poll);
  }
  p[0]=0xb5;p[1]=0x62;p[2]=6;p[3]=action==ACTION_SET?0x8a:0x8b;
  p[6]=0;p[7]=action==ACTION_SET?1:0;p[8]=0;p[9]=0;
  for(unsigned i=0;i<c->key_count;i++) {
    const gnss_config_key_t *k=&c->keys[i];
    if(action==ACTION_SET && (!k->writable || k->value==k->desired))continue;
    size_t n=4U+(action==ACTION_SET?k->size:0U);
    if(pos+n+2U>sizeof(c->tx))return 0;
    put32(p+pos,k->key);pos+=4;
    if(action==ACTION_SET)for(unsigned j=0;j<k->size;j++)p[pos++]=(uint8_t)(k->desired>>(8U*j));
  }
  size_t payload=pos-6U;p[4]=(uint8_t)payload;p[5]=(uint8_t)(payload>>8);
  uint8_t a=0,b=0;
  for(size_t i=2;i<pos;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}
  p[pos++]=a;p[pos++]=b;return (uint16_t)pos;
}
void gnss_time_config_tx_complete(gnss_time_config_t *c,uint8_t ok)
{ if(c && c->tx_active)c->tx_result=ok?1U:2U; }
void gnss_time_config_service(gnss_time_config_t *c,uint64_t now)
{
  if(!c)return;
  if(now<c->last_service_us){fault(c,GNSS_CONFIG_REASON_CLOCK);return;}
  c->last_service_us=now;
  if(c->tx_result) {
    uint8_t result=c->tx_result;c->tx_result=0;c->tx_active=0;
    if(result==2){c->status.tx_failed++;fault(c,GNSS_CONFIG_REASON_TX);return;}
  }
  if(c->status.state==GNSS_CONFIG_FAULT || c->status.state==GNSS_CONFIG_PORT_REQUIRED) {
    if(!c->restart_discovery || c->tx_active || now<c->next_action_us)return;
    c->restart_discovery=0;c->status.state=GNSS_CONFIG_OBSERVING;
    c->status.reason=GNSS_CONFIG_REASON_NONE;c->pending_action=ACTION_MON;
  }
  if(c->tx_active && !age_ok(now,c->sent_us,GNSS_CONFIG_TX_US)) {
    c->status.tx_failed++;fault(c,GNSS_CONFIG_REASON_TX);return;
  }
  if(c->awaiting && !age_ok(now,c->sent_us,GNSS_CONFIG_RESPONSE_US)) {
    c->status.timeouts++;
    if(c->awaiting==WAIT_MON) {
      c->status.state=GNSS_CONFIG_PORT_REQUIRED;c->status.reason=GNSS_CONFIG_REASON_TIMEOUT;
      c->status.discovery_state=GNSS_CONFIG_DISCOVERY_TIMEOUT;c->awaiting=0;c->pending_action=0;
    } else if(c->awaiting==WAIT_TP5) {
      c->status.tp5_timeouts++;phase_revoke(c,GNSS_CONFIG_PHASE_TIMEOUT);
      c->awaiting=0;c->pending_action=0;
      c->next_action_us=c->status.verified_at_us+GNSS_CONFIG_RECHECK_US;
    } else fault(c,GNSS_CONFIG_REASON_TIMEOUT);
    if(c->status.reason==GNSS_CONFIG_REASON_TIMEOUT) {
      /* A lost reply must not permanently disable discovery. Restart only
       * after a quiet interval longer than the existing 2s stale-ACK guard;
       * every recovery must prove the port and exact RAM values again. No
       * retry is armed for explicit NAK/readback/rate/clock faults. */
      c->status.port_verified=0;c->status.receiver_uart=0;
      c->status.port_evidence_id=0;c->status.port_evidence_kind=GNSS_CONFIG_PORT_NONE;
      c->status.tx_path_observed=0;c->status.ram_verified=0;
      c->status.required_messages_observed=0;c->status.integer_contract_verified=0;
      c->contract_evidence_id=0;c->have_phase_snapshot=0;
      phase_revoke(c,GNSS_CONFIG_PHASE_CONFIG_FAULT);
      if(now<=UINT64_MAX-GNSS_CONFIG_STREAM_QUIET_US) {
        c->restart_discovery=1;c->next_action_us=now+GNSS_CONFIG_STREAM_QUIET_US;
      }
      keys(c);
    }
    return;
  }
  if(c->status.state==GNSS_CONFIG_READY && !c->awaiting && !c->pending_action && now>=c->next_action_us) {
    c->monitor_only=1;c->pending_action=ACTION_GET;c->status.rechecks++;
  }
  if(c->status.state==GNSS_CONFIG_FAULT || c->tx_active || c->awaiting ||
      !c->pending_action || now<c->next_action_us)return;
  uint8_t action=c->pending_action;
  c->tx_length=build(c,action);
  if(!c->tx_length){fault(c,GNSS_CONFIG_REASON_TX);return;}
  c->tx_active=1;c->tx_result=0;
  if(!c->send || !c->send(c->tx,c->tx_length,c->user)) {
    c->tx_active=0;c->status.tx_rejected++;fault(c,GNSS_CONFIG_REASON_TX);return;
  }
  c->sent_us=now;c->status.tx_started++;c->pending_action=0;
  c->awaiting=action==ACTION_SET?WAIT_ACK:(action==ACTION_MON?WAIT_MON:(action==ACTION_TP5?WAIT_TP5:WAIT_GET));
  if(action==ACTION_MON) {
    c->status.discovery_queries++;c->status.discovery_state=GNSS_CONFIG_DISCOVERY_WAITING;
    c->status.discovery_started_us=now;c->status.discovery_source_epoch=c->status.source_epoch;
  }
  if(action==ACTION_TP5) {
    c->status.tp5_queries++;c->phase_pending_ram_sequence=c->status.readbacks;
    c->phase_pending_configuration_epoch=c->status.configuration_epoch;
  }
}
static int32_t i32(uint32_t x)
{ return x<=INT32_MAX?(int32_t)x:-1-(int32_t)(UINT32_MAX-x); }
static int16_t i16(const uint8_t *p)
{
  uint16_t x=(uint16_t)((uint16_t)p[0]|(uint16_t)p[1]<<8);
  return x<=INT16_MAX?(int16_t)x:(int16_t)(-1-(int32_t)(UINT16_MAX-x));
}
static uint64_t magnitude(int64_t x)
{ return x<0?(uint64_t)(-x):(uint64_t)x; }
static void finish_tp5(gnss_time_config_t *c)
{
  c->awaiting=0;c->pending_action=0;
  c->next_action_us=c->status.verified_at_us+GNSS_CONFIG_RECHECK_US;
}
static void observe_tp5(gnss_time_config_t *c,const uint8_t *p,uint16_t n,uint64_t rx)
{
  if(c->awaiting!=WAIT_TP5 || rx<c->sent_us || !age_ok(rx,c->sent_us,GNSS_CONFIG_RESPONSE_US))return;
  if(n!=32 || p[0]!=0 || p[2] || p[3]) {c->status.tp5_rejected++;return;}
  if(p[1]!=1) {phase_revoke(c,GNSS_CONFIG_PHASE_UNSUPPORTED);finish_tp5(c);return;}
  if(!c->status.ram_verified || c->phase_pending_ram_sequence!=c->status.readbacks ||
      c->phase_pending_configuration_epoch!=c->status.configuration_epoch) {
    phase_revoke(c,GNSS_CONFIG_PHASE_CONTEXT);finish_tp5(c);return;
  }
  uint32_t flags=u32(p+28);
  uint32_t expected=c->keys[6].value|(c->keys[7].value<<1)|(c->keys[8].value<<2)|
    (c->keys[0].value<<3)|(c->keys[1].value<<4)|(c->keys[9].value<<5)|
    (c->keys[10].value<<6)|(c->keys[11].value<<7);
  /* HPG1.51 section3.10.21: syncMode bits11..13 are FTS-only; accept
   * documented0/1, but never interpret them as non-FTS time-lock evidence. */
  if((flags&~UINT32_C(0x3fff)) || ((flags>>11)&7U)>1U || (flags&0x7ffU)!=expected ||
      u32(p+8)!=c->keys[2].value || u32(p+12)!=c->keys[3].value ||
      u32(p+16)!=c->keys[4].value || u32(p+20)!=c->keys[5].value ||
      (uint16_t)i16(p+4)!=(uint16_t)c->keys[14].value || u32(p+24)!=c->keys[15].value) {
    c->status.tp5_rejected++;c->status.configuration_epoch++;c->contract_evidence_id=0;
    c->have_phase_snapshot=0;phase_revoke(c,GNSS_CONFIG_PHASE_MISMATCH);finish_tp5(c);return;
  }
  int32_t user=i32(u32(p+24));int16_t ant=i16(p+4),rf=i16(p+6);
  uint64_t sum=magnitude(user)+magnitude(ant)+magnitude(rf);
  gnss_time_config_phase_t *s=&c->status.phase;
  if(c->have_phase_snapshot && s->source_epoch==c->status.source_epoch &&
      s->configuration_epoch==c->status.configuration_epoch &&
      (s->user_delay_ns!=user || s->antenna_delay_ns!=ant || s->rf_group_delay_ns!=rf)) {
    c->status.configuration_epoch++;c->contract_evidence_id=0;
  }
  c->status.tp5_responses++;s->tp5_sequence=c->status.tp5_responses;
  s->source_epoch=c->status.source_epoch;s->configuration_epoch=c->status.configuration_epoch;
  s->ram_readback_sequence=c->status.readbacks;s->verified_at_us=rx;
  s->user_delay_ns=user;s->antenna_delay_ns=ant;s->rf_group_delay_ns=rf;
  s->nominal_delay_sum_ns=(uint32_t)sum;s->period_us=c->keys[2].value;s->flags=flags;
  s->physical_error_bound_known=0;
  s->valid=sum<=GNSS_CONFIG_NOMINAL_PHASE_NS && rx<=UINT64_MAX-GNSS_CONFIG_FRESH_US;
  s->reason=s->valid?GNSS_CONFIG_PHASE_VERIFIED:GNSS_CONFIG_PHASE_DELAY;
  s->valid_until_us=s->valid?c->status.verified_at_us+GNSS_CONFIG_FRESH_US:0;
  for(unsigned i=0;i<16;i++)c->phase_keys[i]=c->keys[i].value;
  c->have_phase_snapshot=1;
  finish_tp5(c);
}
static void discovery_unsupported(gnss_time_config_t *c,uint8_t reason)
{
  c->status.state=GNSS_CONFIG_PORT_REQUIRED;c->status.reason=reason;
  c->status.discovery_state=GNSS_CONFIG_DISCOVERY_UNSUPPORTED;c->awaiting=0;c->pending_action=0;
}
static void observe_mon(gnss_time_config_t *c,const uint8_t *p,uint16_t n,uint64_t rx)
{
  if(c->awaiting!=WAIT_MON || rx<c->sent_us || !age_ok(rx,c->sent_us,GNSS_CONFIG_RESPONSE_US)) {
    c->status.discovery_unexpected++;return;
  }
  /* HPG1.51 section3.14.1: version0, header8+nPorts*40. The outputPort
   * belongs to this message, not a repeated-group portId. A coincident
   * periodic message can prove its output port, but cannot prove our TX. */
  if(n>=8 && p[0]!=0) {
    discovery_unsupported(c,GNSS_CONFIG_REASON_DISCOVERY_UNSUPPORTED);return;
  }
  if(n<8 || !p[1] || p[1]>GNSS_CONFIG_DISCOVERY_PORTS || n!=8U+40U*p[1] || p[3] || (p[2]&0xe0U)) {
    c->status.discovery_rejected++;c->status.invalid_responses++;return;
  }
  uint8_t uart1_seen=0;
  for(unsigned i=0;i<p[1];i++) {
    const uint8_t *group=p+8U+40U*i;
    if(group[0]==0 && group[1]==1)uart1_seen=1;
    for(unsigned j=28;j<36;j++)if(group[j]) {
      c->status.discovery_rejected++;c->status.invalid_responses++;return;
    }
    for(unsigned j=0;j<i;j++) {
      const uint8_t *previous=p+8U+40U*j;
      if(group[0]==previous[0] && group[1]==previous[1]) {
        c->status.discovery_rejected++;c->status.invalid_responses++;return;
      }
    }
  }
  c->status.mon_tx_errors=p[2]&3U;c->status.mon_output_port=(p[2]>>2)&7U;
  if(c->status.mon_output_port!=2 && c->status.mon_output_port!=3 &&
      !(c->status.mon_output_port==0 && uart1_seen)) {
    discovery_unsupported(c,GNSS_CONFIG_REASON_DISCOVERY_UNSUPPORTED);return;
  }
  if(c->status.mon_tx_errors) {discovery_unsupported(c,GNSS_CONFIG_REASON_DISCOVERY_ERRORS);return;}
  c->status.discovery_responses++;c->status.discovery_state=GNSS_CONFIG_DISCOVERY_VERIFIED;
  c->status.discovery_source_epoch=c->status.source_epoch;
  /* HPG1.32 documents only txErrors at p[2], not outputPort. The board's
   * PA2/PA3 connector is wired to receiver UART1; MON must list that port.
   * The subsequent exact UART1 RAM audit still proves our TX transaction. */
  select_port(c,c->status.mon_output_port?(uint8_t)(c->status.mon_output_port-1U):1U,
    c->status.discovery_queries,c->status.mon_output_port?GNSS_CONFIG_PORT_MONCOMMS:
    GNSS_CONFIG_PORT_GPIO_UART1,rx);
}
static int parse_values(gnss_time_config_t *c,const uint8_t *p,uint16_t n)
{
  uint32_t seen=0;uint32_t values[GNSS_CONFIG_MAX_KEYS];size_t pos=4;
  if(n<4 || p[0]!=1 || p[1]!=0 || p[2] || p[3])return 0;
  for(unsigned count=0;count<c->key_count;count++) {
    if(pos+4U>n)return 0;
    uint32_t key=u32(p+pos);pos+=4;
    unsigned i=0;for(;i<c->key_count && c->keys[i].key!=key;i++){}
    if(i==c->key_count || (seen&(UINT32_C(1)<<i)))return 0;
    unsigned size=c->keys[i].size;
    if(pos+size>n)return 0;
    uint32_t value=0;for(unsigned j=0;j<size;j++)value|=(uint32_t)p[pos++]<<(8U*j);
    values[i]=value;seen|=UINT32_C(1)<<i;
  }
  if(pos!=n || seen!=((UINT32_C(1)<<c->key_count)-1U))return 0;
  for(unsigned i=0;i<c->key_count;i++)c->keys[i].value=values[i];
  return 1;
}
static int check_rates(gnss_time_config_t *c)
{
  uint32_t meas=c->keys[12].value,nav=c->keys[13].value;
  if(!meas || !nav || nav>127U || meas>UINT32_MAX/nav)return 0;
  uint32_t period=meas*nav;
  /* No navigation slowdown to meet TIM-TP's documented recommendation. The
   * decoder supports arbitrary navigation phase; use divider to keep new time
   * messages at <=1Hz where the current integer navigation period permits. */
  if(period>1000U || 1000U%period)return 0;
  c->status.navigation_period_ms=period;
  if(c->status.port_verified) {
    uint32_t divider=1000U/period;if(divider>255U)return 0;
    c->keys[16].desired=divider;c->keys[17].desired=divider;
    /* TIM-TP is generated in relation to TP; keep rate=1 rather than suppress
     * pulse labels at a higher navigation rate. Conservatively budget up to
     * one 24-byte TIM-TP per navigation epoch until measured on hardware. */
    c->keys[18].desired=1;
    c->status.additional_max_bytes_per_second=56U+24000U/period;
    if(c->keys[19].value!=115200U || c->keys[20].value!=1 || c->keys[21].value!=1)return 0;
  }
  return 1;
}
void gnss_time_config_observe(gnss_time_config_t *c,uint8_t source,uint8_t cls,uint8_t msg,
  const uint8_t *p,uint16_t n,uint64_t rx,uint8_t valid,uint32_t epoch)
{
  if(!c || source!=0)return;
  /* Source epochs are the sole reader's modular generation counter. Old
   * callbacks must not roll a newly discovered receiver connection backward. */
  if(c->have_source_epoch && epoch!=c->status.source_epoch &&
      (uint32_t)(epoch-c->status.source_epoch)>=UINT32_C(0x80000000)) {
    c->status.invalid_responses++;return;
  }
  if((cls==0xff && msg==0xff) || (c->have_source_epoch && c->status.source_epoch!=epoch)) {
    c->status.source_epoch=epoch;c->status.configuration_epoch++;
    fault(c,GNSS_CONFIG_REASON_STREAM);
    c->status.port_verified=0;c->status.receiver_uart=0;c->status.port_evidence_id=0;
    c->status.port_evidence_kind=GNSS_CONFIG_PORT_NONE;c->status.tx_path_observed=0;
    c->status.discovery_state=GNSS_CONFIG_DISCOVERY_STREAM_RESET;
    c->status.last_timegps_us=c->status.last_timels_us=c->status.last_timtp_us=0;
    c->have_source_epoch=1;
    if(valid && rx>=c->last_service_us && rx<=UINT64_MAX-GNSS_CONFIG_STREAM_QUIET_US) {
      c->restart_discovery=1;c->next_action_us=rx+GNSS_CONFIG_STREAM_QUIET_US;
    }
    return;
  }
  c->status.source_epoch=epoch;c->have_source_epoch=1;
  if(!valid || !p || rx<c->last_service_us)return;
  if(cls==0x0a && msg==0x36){observe_mon(c,p,n,rx);return;}
  if(cls==6 && msg==0x31){observe_tp5(c,p,n,rx);return;}
  if(cls==1 && msg==0x20 && n==16)c->status.last_timegps_us=rx;
  if(cls==1 && msg==0x26 && n==24)c->status.last_timels_us=rx;
  if(cls==0x0d && msg==1 && n==16)c->status.last_timtp_us=rx;
  if(cls==5 && (msg==0 || msg==1) && n==2 &&
      ((p[0]==6 && (p[1]==0x8a || p[1]==0x8b || p[1]==0x31)) || (p[0]==0x0a && p[1]==0x36))) {
    if(!c->awaiting || rx<c->sent_us || !age_ok(rx,c->sent_us,GNSS_CONFIG_RESPONSE_US)) {
      c->status.unexpected_acks++;return;
    }
    if(msg==0 && c->awaiting==WAIT_TP5 && p[0]==6 && p[1]==0x31) {
      c->status.tp5_naks++;phase_revoke(c,GNSS_CONFIG_PHASE_NAK);finish_tp5(c);return;
    }
    if(msg==0 && c->awaiting==WAIT_MON && p[0]==0x0a && p[1]==0x36) {
      c->status.naks++;discovery_unsupported(c,GNSS_CONFIG_REASON_NAK);return;
    }
    if(msg==0 && p[0]==6 && ((c->awaiting==WAIT_GET && p[1]==0x8b) || (c->awaiting==WAIT_ACK && p[1]==0x8a))) {
      c->status.naks++;fault(c,GNSS_CONFIG_REASON_NAK);return;
    }
    if(msg==1 && p[0]==6 && c->awaiting==WAIT_ACK && p[1]==0x8a) {
      c->status.tx_path_observed=1;c->awaiting=0;c->pending_action=ACTION_GET;
      c->status.state=GNSS_CONFIG_VERIFYING;c->next_action_us=rx;return;
    }
    c->status.unexpected_acks++;return;
  }
  if(cls!=6 || msg!=0x8b || c->awaiting!=WAIT_GET || rx<c->sent_us ||
      !age_ok(rx,c->sent_us,GNSS_CONFIG_RESPONSE_US))return;
  if(!parse_values(c,p,n)){c->status.invalid_responses++;return;}
  c->status.tx_path_observed=1;c->awaiting=0;c->status.readbacks++;
  if(!check_rates(c)){fault(c,GNSS_CONFIG_REASON_RATE);return;}
  if(!c->status.port_verified) {
    c->status.state=GNSS_CONFIG_PORT_REQUIRED;c->status.reason=GNSS_CONFIG_REASON_PORT;return;
  }
  uint32_t changes=0;
  for(unsigned i=0;i<c->key_count;i++)if(c->keys[i].writable && c->keys[i].value!=c->keys[i].desired)changes++;
  if(changes) {
    if(c->status.state==GNSS_CONFIG_VERIFYING || c->monitor_only) {
      fault(c,GNSS_CONFIG_REASON_READBACK);return;
    }
    c->status.changes=changes;c->status.state=GNSS_CONFIG_SETTING;
    c->pending_action=ACTION_SET;c->next_action_us=rx;return;
  }
  c->status.state=GNSS_CONFIG_READY;c->status.reason=GNSS_CONFIG_REASON_NONE;
  if(c->have_phase_snapshot) {
    for(unsigned i=0;i<16;i++)if(c->phase_keys[i]!=c->keys[i].value) {
      c->status.configuration_epoch++;c->contract_evidence_id=0;
      c->have_phase_snapshot=0;phase_revoke(c,GNSS_CONFIG_PHASE_CONTEXT);break;
    }
  }
  if(!c->status.ram_verified)c->status.configuration_confirmed_us=rx;
  c->status.ram_verified=1;c->status.verified_at_us=rx;
  if(rx>UINT64_MAX-GNSS_CONFIG_RECHECK_US){fault(c,GNSS_CONFIG_REASON_CLOCK);return;}
  c->pending_action=ACTION_TP5;c->next_action_us=rx;
}
int gnss_time_config_delivery_contract(gnss_time_config_t *c,uint32_t epoch,uint64_t from,
  uint64_t until,uint32_t bound,uint32_t evidence,uint64_t now)
{
  if(!c || !evidence || epoch!=c->status.source_epoch || !bound || bound>=1000000U ||
      from>now || now>=until || until-from>60000000U || c->status.state!=GNSS_CONFIG_READY)return 0;
  c->contract_epoch=epoch;c->contract_from_us=from;c->contract_until_us=until;
  c->contract_max_delivery_us=bound;c->contract_evidence_id=evidence;return 1;
}
uint8_t gnss_time_config_integer_proof(const gnss_time_config_t *c,uint64_t now)
{
  if(!c || c->status.state!=GNSS_CONFIG_READY || !c->status.ram_verified ||
      !c->status.port_verified || !c->status.tx_path_observed || !c->contract_evidence_id ||
      c->contract_epoch!=c->status.source_epoch || now<c->contract_from_us || now>=c->contract_until_us ||
      !age_ok(now,c->status.verified_at_us,GNSS_CONFIG_FRESH_US) ||
      c->status.last_timegps_us<c->status.configuration_confirmed_us ||
      c->status.last_timels_us<c->status.configuration_confirmed_us ||
      c->status.last_timtp_us<c->status.configuration_confirmed_us)return 0;
  return age_ok(now,c->status.last_timegps_us,2000000U) &&
    age_ok(now,c->status.last_timels_us,2000000U) && age_ok(now,c->status.last_timtp_us,2000000U);
}
gnss_time_config_status_t gnss_time_config_status(const gnss_time_config_t *c,uint64_t now)
{
  gnss_time_config_status_t s;
  memset(&s,0,sizeof(s));if(!c)return s;s=c->status;
  if(!age_ok(now,s.verified_at_us,GNSS_CONFIG_FRESH_US))s.ram_verified=0;
  s.required_messages_observed=s.ram_verified && s.last_timegps_us>=s.configuration_confirmed_us &&
    s.last_timels_us>=s.configuration_confirmed_us && s.last_timtp_us>=s.configuration_confirmed_us &&
    age_ok(now,s.last_timegps_us,2000000U) && age_ok(now,s.last_timels_us,2000000U) &&
    age_ok(now,s.last_timtp_us,2000000U);
  s.integer_contract_verified=gnss_time_config_integer_proof(c,now);
  s.delivery_max_us=s.integer_contract_verified?c->contract_max_delivery_us:0;
  s.delivery_evidence_id=s.integer_contract_verified?c->contract_evidence_id:0;
  s.delivery_until_us=s.integer_contract_verified?c->contract_until_us:0;
  s.phase=gnss_time_config_phase_evidence(c,now);return s;
}
gnss_time_config_phase_t gnss_time_config_phase_evidence(const gnss_time_config_t *c,uint64_t now)
{
  gnss_time_config_phase_t p;
  memset(&p,0,sizeof(p));if(!c)return p;p=c->status.phase;p.physical_error_bound_known=0;
  if(!p.valid)return p;
  if(c->status.state!=GNSS_CONFIG_READY || !c->status.ram_verified) {
    p.valid=0;p.reason=GNSS_CONFIG_PHASE_CONFIG_FAULT;
  } else if(p.source_epoch!=c->status.source_epoch || p.configuration_epoch!=c->status.configuration_epoch) {
    p.valid=0;p.reason=GNSS_CONFIG_PHASE_CONTEXT;
  } else if(!age_ok(now,p.verified_at_us,GNSS_CONFIG_FRESH_US) ||
      !age_ok(now,c->status.verified_at_us,GNSS_CONFIG_FRESH_US) || now>=p.valid_until_us) {
    p.valid=0;p.reason=GNSS_CONFIG_PHASE_STALE;
  }
  return p;
}
