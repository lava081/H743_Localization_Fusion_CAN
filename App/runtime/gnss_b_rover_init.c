/* u-blox F9 HPG1.32 UBX-22008968 R01: CFG-VALGET/VALSET and the
 * CFG-UART*, CFG-RATE, CFG-TMODE, CFG-MSGOUT key tables. Fixed B rover
 * commissioning; does not provide a general-purpose UBX transmitter. */
#include "gnss_b_rover_init.h"
#include <string.h>

static const uint32_t keys[GNSS_B_ROVER_KEYS]={
  0x40520001U,0x10520005U,0x10730001U,0x10730004U,
  0x10740001U,0x10740002U,0x10740004U,
  0x40530001U,0x10530005U,0x10750004U,0x10760004U,
  0x20030001U,0x20910007U,0x2091008eU,
  0x209102ffU,0x20910300U,0x20910382U,0x20910383U,
  0x30210001U,0x30210002U,0x20210003U
};
static const uint32_t a_keys[4]={0x30210001U,0x30210002U,0x20210003U,0x40530001U};
static unsigned width(uint32_t key)
{return (key>>28)==4U?4U:(key>>28)==3U?2U:1U;}
static uint32_t get(const uint8_t *p,unsigned n)
{uint32_t v=0;for(unsigned i=0;i<n;i++)v|=(uint32_t)p[i]<<(8U*i);return v;}
static void put(uint8_t *p,uint32_t v,unsigned n)
{for(unsigned i=0;i<n;i++)p[i]=(uint8_t)(v>>(8U*i));}
static uint64_t after(uint64_t now,uint64_t duration)
{return now>UINT64_MAX-duration?UINT64_MAX:now+duration;}
static void transition(gnss_b_rover_init_t *s,uint8_t state,uint64_t now)
{s->state=state;s->stage_us=now;s->awaiting=0;}
static void fail(gnss_b_rover_init_t *s,uint8_t reason,uint64_t now)
{
  if(!s->reason)s->reason=reason;
  transition(s,GNSS_B_INIT_RESTORE,now);
}
uint8_t gnss_b_rover_active(const gnss_b_rover_init_t *s)
{return s && s->state<GNSS_B_INIT_DONE;}
uint8_t gnss_b_rover_blocked(const gnss_b_rover_init_t *s)
{return s && (s->tx_active || s->state==GNSS_B_INIT_STALLED || s->baud_unresolved);}
void gnss_b_rover_init(gnss_b_rover_init_t *s,gnss_b_rover_send_fn send,
  gnss_b_rover_baud_fn baud,gnss_b_rover_abort_fn abort,void *user,uint64_t now)
{
  if(!s)return;
  memset(s,0,sizeof(*s));s->send=send;s->rebaud=baud;s->abort=abort;s->user=user;
  s->started_us=s->last_us=s->stage_us=now;s->baud=115200U;
  const uint32_t defaults[GNSS_B_ROVER_KEYS]={
    115200,1,1,1,1,0,0, 115200,1,1,0, 0,1,1, 0,0,0,0, 200,1,0
  };
  memcpy(s->desired,defaults,sizeof(defaults));
}
uint8_t gnss_b_rover_tx_complete(gnss_b_rover_init_t *s,uint8_t source,uint8_t ok)
{
  if(!s || !s->tx_active || source!=s->source)return 0;
  s->tx_result=ok?1U:2U;return 1;
}
/* Exact explicit keysets only. Partial flash baselines are possible when a
 * receiver uses factory defaults; RAM and final FLASH verification are exact. */
static int parse(const uint8_t *p,uint16_t n,const uint32_t *wanted,unsigned count,
  uint8_t layer,uint32_t *values,uint32_t *seen)
{
  if(!p || n<4 || p[0]!=1 || p[1]!=layer || p[2] || p[3])return 0;
  *seen=0;size_t pos=4;
  while(pos<n) {
    if(n-pos<4U)return 0;
    uint32_t key=get(p+pos,4);pos+=4;
    unsigned i=0;for(;i<count;i++)if(wanted[i]==key)break;
    if(i==count || (*seen&(1U<<i)))return 0;
    unsigned w=width(key);if(n-pos<w)return 0;
    uint32_t value=get(p+pos,w);pos+=w;
    if((key>>28)==1U && value>1U)return 0;
    values[i]=value;*seen|=1U<<i;
  }
  return 1;
}
static size_t packet(gnss_b_rover_init_t *s)
{
  uint8_t *p=s->tx;memset(p,0,sizeof(s->tx));p[0]=0xb5;p[1]=0x62;
  int mon=s->state==GNSS_B_INIT_B_MON,writing=s->state==GNSS_B_INIT_WRITE;
  p[2]=mon?0x0a:6;p[3]=mon?0x36:writing?0x8a:0x8b;
  size_t pos=mon?6U:10U;
  if(!mon) {
    /* VALGET layer2=FLASH; VALSET layers7=RAM+BBR+FLASH, version0. */
    p[7]=writing?7U:(s->state==GNSS_B_INIT_FLASH || s->state==GNSS_B_INIT_VERIFY_FLASH)?2U:
      (s->state==GNSS_B_INIT_BBR || s->state==GNSS_B_INIT_VERIFY_BBR)?1U:0U;
    const uint32_t *ks=s->state==GNSS_B_INIT_A_READ?a_keys:keys;
    unsigned count=s->state==GNSS_B_INIT_A_READ?4U:GNSS_B_ROVER_KEYS;
    for(unsigned i=0;i<count;i++) {
      put(p+pos,ks[i],4);pos+=4;
      if(writing) {unsigned w=width(ks[i]);put(p+pos,s->desired[i],w);pos+=w;}
    }
  }
  put(p+4,(uint32_t)(pos-6U),2);
  uint8_t a=0,b=0;for(size_t i=2;i<pos;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}
  p[pos++]=a;p[pos++]=b;return pos;
}
static void request_baud(gnss_b_rover_init_t *s,uint32_t baud,uint8_t resume,uint64_t now)
{
  s->requested_baud=baud;s->resume_state=resume;s->have_epoch[1]=0;
  transition(s,GNSS_B_INIT_REBAUD,now);
}
void gnss_b_rover_service(gnss_b_rover_init_t *s,uint64_t now)
{
  if(!s || (!gnss_b_rover_active(s) && !gnss_b_rover_blocked(s)))return;
  if(now<s->last_us)fail(s,GNSS_B_INIT_CLOCK,now);
  s->last_us=now;
  if(s->tx_result) {
    uint8_t result=s->tx_result;s->tx_result=0;s->tx_active=0;
    if(result!=1)fail(s,GNSS_B_INIT_TX,now);
    else if(s->request_state==GNSS_B_INIT_WRITE && s->state==GNSS_B_INIT_WRITE) {
      /* Changing UART1 baud may lose the ACK. Never retry the persistent
       * write: let the complete request drain, switch MCU, then read both
       * layers at the desired baud. Success requires these readbacks. */
      s->settle_until_us=after(now,UINT64_C(200000));
      transition(s,GNSS_B_INIT_SETTLE,now);
    }
    if(s->state==GNSS_B_INIT_STALLED)transition(s,GNSS_B_INIT_RESTORE,now);
  }
  if(s->tx_active) {
    if(now>=s->sent_us && now-s->sent_us>GNSS_B_ROVER_TX_US && !s->abort_requested) {
      s->reason=GNSS_B_INIT_TX;s->abort_requested=1;
      /* Keep the buffer immutable even if HAL rejects or never completes
       * abort. No further TX, baud switch, or normal owner may proceed. */
      s->state=GNSS_B_INIT_STALLED;s->awaiting=0;
      if(s->abort)(void)s->abort(s->source,s->user);
    }
    return;
  }
  if(s->state>=GNSS_B_INIT_DONE)return;
  if(s->state!=GNSS_B_INIT_RESTORE &&
      (now<s->started_us || now-s->started_us>GNSS_B_ROVER_TOTAL_US))fail(s,GNSS_B_INIT_TIMEOUT,now);
  if(s->state==GNSS_B_INIT_RESTORE || s->state==GNSS_B_INIT_REBAUD) {
    uint32_t baud=s->state==GNSS_B_INIT_RESTORE?115200U:s->requested_baud;
    /* Always ask the adapter, including RESTORE at nominal115200: a timed
     * out asynchronous switch may have changed hardware before completion. */
    int result=s->rebaud?s->rebaud(baud,s->user):-1;
    if(result==1) {
      s->baud=baud;s->baud_unresolved=0;
      if(s->state==GNSS_B_INIT_RESTORE)transition(s,GNSS_B_INIT_FAILED,now);
      else {
        uint8_t resume=s->resume_state;
        if(s->write_nak)fail(s,GNSS_B_INIT_NAK,now);
        else transition(s,resume,now);
      }
    } else if(result<0 || now-s->stage_us>GNSS_B_ROVER_TX_US) {
      s->baud_unresolved=1;s->reason=GNSS_B_INIT_BAUD;transition(s,GNSS_B_INIT_FAILED,now);
    } else s->baud_unresolved=1;
    return;
  }
  if(s->state==GNSS_B_INIT_SETTLE) {
    if(now>=s->settle_until_us)request_baud(s,115200U,GNSS_B_INIT_VERIFY_RAM,now);
    return;
  }
  if(s->awaiting) {
    if(now>=s->sent_us && now-s->sent_us>GNSS_B_ROVER_RESPONSE_US) {
      if(s->state==GNSS_B_INIT_B_MON && !s->attempted_38400) {
        s->attempted_38400=1;request_baud(s,38400U,GNSS_B_INIT_B_MON,now);
      } else fail(s,GNSS_B_INIT_TIMEOUT,now);
    }
    return;
  }
  if(now-s->stage_us>GNSS_B_ROVER_RESPONSE_US) {fail(s,GNSS_B_INIT_TX,now);return;}
  s->source=s->state==GNSS_B_INIT_A_READ?0U:1U;
  s->tx_length=(uint16_t)packet(s);s->request_state=s->state;s->tx_result=0;
  s->tx_active=1;s->awaiting=1;s->sent_us=now;s->abort_requested=0;
  if(!s->send || !s->send(s->source,s->tx,s->tx_length,s->user)) {
    s->tx_active=0;s->awaiting=0;s->rejected++;return;
  }
  s->queries++;
  if(s->state==GNSS_B_INIT_WRITE) {s->write_attempts++;s->write_sent_us=now;}
}
void gnss_b_rover_observe(gnss_b_rover_init_t *s,uint8_t source,uint8_t cls,
  uint8_t msg,const uint8_t *p,uint16_t n,uint64_t now,uint8_t valid,uint32_t epoch)
{
  if(!s || !gnss_b_rover_active(s) || source>1)return;
  /* Epoch changes during baud probing are expected. Once any configuration
   * snapshot is associated, a genuine discontinuity fails this one attempt. */
  if(s->have_epoch[source] && s->source_epoch[source]!=epoch &&
      s->state!=GNSS_B_INIT_B_MON && s->state!=GNSS_B_INIT_REBAUD &&
      s->state!=GNSS_B_INIT_RESTORE) {fail(s,GNSS_B_INIT_STREAM,now);return;}
  /* CFG ACKs commonly arrive after physical TC, while awaiting is already
   * clear in SETTLE. The sole startup owner permits association in this
   * finite write window; neither ACK nor its absence proves persistence. */
  if(valid && p && source==1 && s->write_attempts && now>=s->write_sent_us &&
      now-s->write_sent_us<=UINT64_C(1000000) &&
      cls==5 && (msg==0 || msg==1) && n==2 && p[0]==6 && p[1]==0x8a) {
    if(msg)s->write_ack=1;
    else {s->write_nak=1;fail(s,GNSS_B_INIT_NAK,now);}
    return;
  }
  if(!valid || !p || !s->awaiting || source!=s->source ||
      now<s->sent_us || now-s->sent_us>GNSS_B_ROVER_RESPONSE_US)return;
  if(cls==5 && msg==0 && n==2 && p[0]==6 && p[1]==0x8b) {
    /* No saved flash keyset is normal before first commissioning. A failed
     * final persistent readback is terminal, never another flash write. */
    if(s->state==GNSS_B_INIT_BBR)transition(s,GNSS_B_INIT_FLASH,now);
    else if(s->state==GNSS_B_INIT_FLASH)transition(s,GNSS_B_INIT_WRITE,now);
    else fail(s,GNSS_B_INIT_NAK,now);
    return;
  }
  if(s->state==GNSS_B_INIT_B_MON) {
    if(cls!=0x0a || msg!=0x36)return;
    unsigned ports=n>=8?p[1]:0,output=n>=8?(p[2]>>2)&7U:0;
    if(n<48 || p[0] || !ports || ports>8 || n!=8U+40U*ports || p[3] || (p[2]&0xe3U)) {
      fail(s,GNSS_B_INIT_MALFORMED,now);return;
    }
    /* HPG1.32 does not document outputPort bits. Physical wiring fixes UART1;
     * newer FW with an explicit conflicting UART2 witness is rejected. */
    if(output && output!=2) {fail(s,GNSS_B_INIT_PORT,now);return;}
    uint8_t uart1_seen=0;
    for(unsigned i=0;i<ports;i++) {
      const uint8_t *group=p+8U+40U*i;
      if(group[0]==0 && group[1]==1)uart1_seen=1;
      for(unsigned j=28;j<36;j++)if(group[j]) {fail(s,GNSS_B_INIT_MALFORMED,now);return;}
      for(unsigned j=0;j<i;j++)if(!memcmp(group,p+8U+40U*j,2)) {
        fail(s,GNSS_B_INIT_MALFORMED,now);return;
      }
    }
    if(!uart1_seen) {fail(s,GNSS_B_INIT_PORT,now);return;}
    s->have_epoch[1]=1;s->source_epoch[1]=epoch;
    transition(s,GNSS_B_INIT_RAM,now);return;
  }
  if(cls!=6 || msg!=0x8b || s->state==GNSS_B_INIT_WRITE)return;
  uint32_t values[GNSS_B_ROVER_KEYS]={0},seen=0;
  uint8_t is_a=s->state==GNSS_B_INIT_A_READ;
  uint8_t flash=s->state==GNSS_B_INIT_FLASH || s->state==GNSS_B_INIT_VERIFY_FLASH;
  uint8_t bbr=s->state==GNSS_B_INIT_BBR || s->state==GNSS_B_INIT_VERIFY_BBR;
  unsigned count=is_a?4U:GNSS_B_ROVER_KEYS;
  if(!parse(p,n,is_a?a_keys:keys,count,flash?2U:bbr?1U:0U,values,&seen)) {
    fail(s,GNSS_B_INIT_MALFORMED,now);return;
  }
  uint32_t all=(1U<<count)-1U;
  if(seen!=all && s->state!=GNSS_B_INIT_FLASH && s->state!=GNSS_B_INIT_BBR) {
    fail(s,GNSS_B_INIT_READBACK,now);return;
  }
  s->have_epoch[source]=1;s->source_epoch[source]=epoch;s->readbacks++;
  if(is_a) {
    /* At most10Hz/8N1 on the existing link. Never guess A's navigation rate
     * or reconfigure A to make a mismatching B profile appear consistent. */
    if(values[0]<100 || values[0]>1000 || values[1]!=1 || values[2]>4 ||
        (values[3]!=38400 && values[3]!=115200 && values[3]!=230400 && values[3]!=460800)) {
      fail(s,GNSS_B_INIT_A_PROFILE,now);return;
    }
    s->desired[18]=values[0];s->desired[19]=values[1];s->desired[20]=values[2];s->desired[7]=values[3];
    transition(s,GNSS_B_INIT_B_MON,now);return;
  }
  int matches=seen==all;
  for(unsigned i=0;i<count;i++)if(values[i]!=s->desired[i])matches=0;
  if(s->state==GNSS_B_INIT_RAM) {
    s->ram_matches=(uint8_t)matches;transition(s,GNSS_B_INIT_BBR,now);
  } else if(s->state==GNSS_B_INIT_BBR) {
    s->bbr_matches=(uint8_t)matches;transition(s,GNSS_B_INIT_FLASH,now);
  } else if(s->state==GNSS_B_INIT_FLASH) {
    s->flash_matches=(uint8_t)matches;
    if(matches && s->ram_matches && s->bbr_matches) {
      s->skipped_write=1;s->ram_verified=s->bbr_verified=s->flash_verified=1;
      transition(s,GNSS_B_INIT_DONE,now);
    } else transition(s,GNSS_B_INIT_WRITE,now);
  } else if(!matches)fail(s,GNSS_B_INIT_READBACK,now);
  else if(s->state==GNSS_B_INIT_VERIFY_RAM) {
    s->ram_verified=1;transition(s,GNSS_B_INIT_VERIFY_BBR,now);
  } else if(s->state==GNSS_B_INIT_VERIFY_BBR) {
    s->bbr_verified=1;transition(s,GNSS_B_INIT_VERIFY_FLASH,now);
  } else if(s->state==GNSS_B_INIT_VERIFY_FLASH) {
    s->flash_verified=1;transition(s,GNSS_B_INIT_DONE,now);
  }
}
