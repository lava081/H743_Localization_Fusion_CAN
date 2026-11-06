/* Production module tests; protocol authority: protocol/h743/v3/h743.proto. */
#include "gnss_correction_relay.h"
#include "gnss_time_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t moving[5]={0x5d,0x4c,0xf2,0x49,0x58};
static const uint8_t rover[5]={0x59,0x4c,0x2a,0xcf,0x1c};
static const uint8_t nonce[16]={1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
typedef struct {
  gnss_correction_relay_t relay;
  unsigned calls;uint8_t source,last[GNSS_RELAY_FRAME_BYTES];
  const uint8_t *owned;size_t length;int reject;uint64_t now;unsigned uid_mode;
} fixture_t;
static int send(uint8_t source,const uint8_t *p,size_t n,void *user)
{
  fixture_t *f=user;assert(n<=sizeof(f->last));
  if(f->reject)return 0;
  f->calls++;f->source=source;f->owned=p;f->length=n;memcpy(f->last,p,n);return 1;
}
static void put32(uint8_t *p,uint32_t n)
{for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(n>>(8U*i));}
static void init(fixture_t *f)
{
  memset(f,0,sizeof(*f));f->now=1;
  gnss_relay_init(&f->relay,send,f,f->now);
  for(unsigned i=0;i<2;i++)gnss_relay_observe(&f->relay,(uint8_t)i,1,3,0,0,f->now,1,1);
  f->now+=GNSS_RELAY_SOURCE_QUIET_US;
}
static void mon(uint8_t *p,uint8_t uart)
{memset(p,0,48);p[1]=1;p[2]=(uint8_t)((uart+1U)<<2);p[9]=1;}
static uint16_t cfg(uint8_t *p,uint8_t uart,uint8_t is_moving,uint8_t rtcm)
{
  uint32_t keys[6]={uart==2?0x40530001U:0x40520001U,
    uart==2?0x10750001U:0x10730001U,uart==2?0x10750004U:0x10730004U,
    uart==2?0x10760001U:0x10740001U,0x10760004U,0x20910300U};
  memset(p,0,48);p[0]=1;unsigned at=4;
  for(unsigned i=0;i<6;i++) {
    put32(p+at,keys[i]);at+=4;
    if(!i){put32(p+at,115200);at+=4;}
    else p[at++]=i==2?rtcm:i==5?is_moving:1;
  }
  return (uint16_t)at;
}
static void reply(fixture_t *f,unsigned moving_source,uint8_t rtcm)
{
  uint8_t p[48];uint16_t n;uint8_t cls=f->last[2],id=f->last[3],source=f->source;
  assert(gnss_relay_tx_complete(&f->relay,source,1)==GNSS_RELAY_TX_DISCOVERY);
  if(cls==0x27) {
    memset(p,0,9);p[0]=1;memcpy(p+4,source==moving_source?moving:rover,5);n=9;
    if(f->uid_mode==1)memset(p+4,0,5);
    if(f->uid_mode==2)memcpy(p+4,source==moving_source?rover:moving,5);
    if(f->uid_mode==3)memcpy(p+4,moving,5);
    if(f->uid_mode==4)memset(p+4,(int)(source+1U),5);
    if(f->uid_mode==5)p[0]=0; /* unsupported/malformed optional UID */
  } else if(cls==0x0a){mon(p,1);if(f->uid_mode==6)p[2]=0;n=48;}
  else {assert(cls==6 && id==0x8b);n=cfg(p,1,(uint8_t)(source==moving_source),rtcm);}
  gnss_relay_observe(&f->relay,source,cls,id,p,n,f->now,1,1);
  f->now+=1000;gnss_relay_service(&f->relay,f->now,0);
}
static void prove(fixture_t *f,unsigned moving_source,uint8_t rtcm)
{
  init(f);gnss_relay_service(&f->relay,f->now,0);
  for(unsigned i=0;i<6;i++)reply(f,moving_source,rtcm);
  assert(f->calls==6);
  gnss_relay_status_t s=gnss_relay_status(&f->relay,f->now);
  assert(s.target_ready==(rtcm!=0 && moving_source==0));
  if(s.target_ready){assert(s.target_source==0);assert(s.source_epoch==1);}
}
static size_t frame(uint8_t *p,unsigned payload)
{
  assert(payload<=1023);p[0]=0xd3;p[1]=(uint8_t)(payload>>8);p[2]=(uint8_t)payload;
  for(unsigned i=0;i<payload;i++)p[i+3]=(uint8_t)(i*7U+13U);
  uint32_t crc=0;
  for(unsigned i=0;i<payload+3;i++) {
    crc^=(uint32_t)p[i]<<16;
    for(unsigned bit=0;bit<8;bit++)crc=(crc<<1)^((crc&0x800000U)?0x1864cfbU:0);
    crc&=0xffffff;
  }
  p[payload+3]=(uint8_t)(crc>>16);p[payload+4]=(uint8_t)(crc>>8);p[payload+5]=(uint8_t)crc;
  return payload+6U;
}
static void open_session(fixture_t *f)
{assert(gnss_relay_open(&f->relay,nonce,moving,f->relay.status.target_epoch,f->now)==GNSS_RELAY_OK);}
static int fragment(fixture_t *f,uint32_t id,uint16_t at,uint16_t total,const uint8_t *p,uint8_t n,uint16_t ttl)
{return gnss_relay_fragment(&f->relay,nonce,f->relay.status.target_epoch,id,at,total,p,n,ttl,f->now);}
static void queue(fixture_t *f,const uint8_t *p,size_t n,uint32_t id)
{
  for(unsigned at=0;at<n;) {
    uint8_t count=(uint8_t)(n-at>64?64:n-at);
    assert(fragment(f,id,(uint16_t)at,(uint16_t)n,p+at,count,1000)==GNSS_RELAY_OK);
    at+=count;f->now+=100;
  }
  assert(f->relay.status.state==GNSS_RELAY_QUEUED);
}
static void test_identity(void)
{
  fixture_t f;prove(&f,0,1);assert(f.relay.status.receiver_uart==1);
  prove(&f,1,1);assert(!f.relay.status.target_ready); /* swapped roles cannot move the route */
  prove(&f,0,0);assert(gnss_relay_open(&f.relay,nonce,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_NOT_READY);
  prove(&f,0,1);memcpy(f.relay.receiver[1].uid,moving,5);
  assert(gnss_relay_status(&f.relay,f.now).target_ready); /* duplicate diagnostic UID */
  prove(&f,0,1);f.relay.receiver[1].moving_rate=1;
  assert(!gnss_relay_status(&f.relay,f.now).target_ready);
  prove(&f,0,1);uint8_t wrong[5]={1,2,3,4,5};
  assert(gnss_relay_open(&f.relay,nonce,wrong,f.relay.status.target_epoch,f.now)==GNSS_RELAY_OK);
}
static void test_gpio_roles_without_uid(void)
{
  fixture_t f;uint8_t unused_uid[5]={0};
  for(unsigned mode=1;mode<=6;mode++) {
    init(&f);f.uid_mode=mode;gnss_relay_service(&f.relay,f.now,0);
    for(unsigned i=0;i<6;i++)reply(&f,0,1);
    gnss_relay_status_t status=gnss_relay_status(&f.relay,f.now);
    assert(status.target_ready && status.target_source==0);
    assert(gnss_relay_open(&f.relay,nonce,unused_uid,status.target_epoch,f.now)==GNSS_RELAY_OK);
    assert(gnss_relay_keepalive(&f.relay,nonce,rover,status.target_epoch,1,++f.now)==GNSS_RELAY_OK);
    uint8_t rtcm[20];size_t n=frame(rtcm,5);queue(&f,rtcm,n,1);
    gnss_relay_service(&f.relay,++f.now,0);
    assert(f.source==0 && f.relay.tx_owner==GNSS_RELAY_TX_RTCM);
  }
  /* No SEC-UNIQID reply on either GPIO must still allow MON/CFG proof. */
  init(&f);gnss_relay_service(&f.relay,f.now,0);
  for(unsigned steps=0;steps<12 && !f.relay.status.target_ready;steps++) {
    if(f.last[2]==0x27) {
      uint8_t source=f.source;
      assert(gnss_relay_tx_complete(&f.relay,source,1)==GNSS_RELAY_TX_DISCOVERY);
      f.now+=GNSS_RELAY_RESPONSE_US+1;gnss_relay_service(&f.relay,f.now,1);
      assert(f.relay.receiver[source].stage==1 && !f.relay.receiver[source].awaiting);
      f.now+=GNSS_RELAY_RETRY_US;gnss_relay_service(&f.relay,f.now,0);
    } else reply(&f,0,1);
  }
  assert(f.relay.status.target_ready && !memcmp(f.relay.receiver[0].uid,unused_uid,5) &&
    !memcmp(f.relay.receiver[1].uid,unused_uid,5));
  /* Neither swapped configuration nor an unusable B UART qualifies the route. */
  prove(&f,1,1);assert(!f.relay.status.target_ready);
  prove(&f,0,1);f.relay.receiver[1].baud=38400;
  assert(!gnss_relay_status(&f.relay,f.now).target_ready);
  prove(&f,0,1);f.relay.receiver[1].ubx_output=0;
  assert(!gnss_relay_status(&f.relay,f.now).target_ready);
}
static void test_discovery_validation(void)
{
  fixture_t f;init(&f);gnss_relay_service(&f.relay,f.now,0);
  uint8_t p[48]={1,0,0,0,1,2,3,4,5};
  gnss_relay_observe(&f.relay,1,0x27,3,p,9,f.now,1,1); /* wrong source */
  assert(f.relay.receiver[0].awaiting);
  gnss_relay_observe(&f.relay,0,0x27,3,p,9,f.now,0,1); /* no clock */
  assert(f.relay.receiver[0].awaiting);
  p[1]=1;gnss_relay_observe(&f.relay,0,0x27,3,p,9,f.now,1,1);
  assert(!f.relay.receiver[0].proof_valid && f.relay.receiver[0].stage==1 && !f.relay.status.discovery_rejected); /* optional malformed UID */
  assert(!gnss_relay_config_can_service(&f.relay)); /* TX buffer still owned */
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_DISCOVERY);
  gnss_relay_service(&f.relay,++f.now,1);assert(gnss_relay_config_can_service(&f.relay));
  init(&f);gnss_relay_service(&f.relay,f.now,0);reply(&f,0,1);reply(&f,0,1);
  assert(f.last[2]==0x0a);mon(p,1);p[2]|=1;
  gnss_relay_observe(&f.relay,f.source,0x0a,0x36,p,48,f.now,1,1);
  assert(f.relay.status.discovery_rejected==1);
  init(&f);gnss_relay_service(&f.relay,f.now,0);
  for(unsigned i=0;i<4;i++)reply(&f,0,1);
  assert(f.last[2]==6);uint16_t n=cfg(p,1,1,1);p[n-1]=0;
  /* duplicate key instead of the final rate key */
  memcpy(p+n-5,p+4,4);
  gnss_relay_observe(&f.relay,f.source,6,0x8b,p,n,f.now,1,1);
  assert(f.relay.status.discovery_rejected==1);
}
static void test_complete_and_crc(void)
{
  fixture_t f;uint8_t p[1029];size_t n=frame(p,1023);
  prove(&f,0,1);open_session(&f);queue(&f,p,n,1);
  unsigned calls=f.calls;gnss_relay_service(&f.relay,++f.now,1);assert(f.calls==calls);
  gnss_relay_service(&f.relay,++f.now,0);assert(f.calls==calls+1 && f.length==1029 && f.source==0);
  assert(!memcmp(f.last,p,n));assert(f.owned==f.relay.frame);
  assert(!gnss_relay_status(&f.relay,f.now).credit_bytes);
  assert(gnss_relay_tx_complete(&f.relay,1,1)==GNSS_RELAY_TX_NONE);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_RTCM);
  f.now+=90000;gnss_relay_service(&f.relay,f.now,0);
  assert(f.relay.status.tx_completed==1 && f.relay.status.completed_frame_id==1);
  assert(f.relay.status.state==GNSS_RELAY_COMPLETE && f.relay.status.next_offset==1029);
  assert(fragment(&f,1,1024,(uint16_t)n,p+1024,5,1000)==GNSS_RELAY_DUPLICATE);
  assert(f.relay.status.tx_started==1 && f.relay.status.tx_completed==1);
  assert(gnss_relay_status(&f.relay,f.now).credit_bytes==64);
  assert(fragment(&f,1,0,(uint16_t)n,p,64,1000)==GNSS_RELAY_ORDER);
  prove(&f,0,1);open_session(&f);n=frame(p,20);p[n-1]^=1;
  assert(fragment(&f,2,0,(uint16_t)n,p,(uint8_t)n,1000)==GNSS_RELAY_CRC);
  assert(f.relay.status.tx_started==0 && f.relay.status.crc_errors==1);
  n=frame(p,20);p[1]|=4;
  assert(fragment(&f,3,0,(uint16_t)n,p,(uint8_t)n,1000)==GNSS_RELAY_CRC);
}
static void test_fragment_faults(void)
{
  fixture_t f;uint8_t p[1029];size_t n=frame(p,200);prove(&f,0,1);open_session(&f);
  assert(fragment(&f,1,64,(uint16_t)n,p+64,64,1000)==GNSS_RELAY_ORDER);
  assert(fragment(&f,1,0,(uint16_t)n,p,65,1000)==GNSS_RELAY_LENGTH);
  assert(fragment(&f,1,0,1030,p,64,1000)==GNSS_RELAY_LENGTH);
  assert(fragment(&f,1,0,(uint16_t)n,p,64,1000)==GNSS_RELAY_OK);
  uint64_t deadline=f.relay.deadline_us;f.now+=1000;
  assert(fragment(&f,1,0,(uint16_t)n,p,64,1000)==GNSS_RELAY_DUPLICATE);
  assert(f.relay.deadline_us==deadline && f.relay.used==64);
  assert(fragment(&f,1,128,(uint16_t)n,p+128,64,1000)==GNSS_RELAY_ORDER);
  assert(fragment(&f,2,64,(uint16_t)n,p+64,64,1000)==GNSS_RELAY_ORDER);
  assert(fragment(&f,1,64,(uint16_t)n,p+64,64,1000)==GNSS_RELAY_OK);
  assert(fragment(&f,1,128,(uint16_t)n,p+128,64,1000)==GNSS_RELAY_OK);
  assert(fragment(&f,1,192,(uint16_t)n,p+192,14,1000)==GNSS_RELAY_OK);
  assert(fragment(&f,1,192,(uint16_t)n,p+192,14,1000)==GNSS_RELAY_DUPLICATE);
  assert(f.relay.deadline_us==deadline);
  prove(&f,0,1);open_session(&f);
  assert(fragment(&f,1,0,(uint16_t)n,p,64,10)==GNSS_RELAY_OK);
  f.now+=10000;assert(fragment(&f,1,64,(uint16_t)n,p+64,64,1000)==GNSS_RELAY_ORDER);
  assert(f.relay.status.expired==1 && f.relay.status.state==GNSS_RELAY_IDLE);
  assert(fragment(&f,1,0,(uint16_t)n,p,64,1000)==GNSS_RELAY_ORDER);
}
static void test_session_epoch(void)
{
  fixture_t f;uint8_t p[64],other[16];size_t n=frame(p,10);prove(&f,0,1);open_session(&f);
  memcpy(other,nonce,16);other[15]^=1;
  assert(gnss_relay_open(&f.relay,other,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_BUSY);
  assert(gnss_relay_fragment(&f.relay,other,f.relay.status.target_epoch,1,0,(uint16_t)n,p,(uint8_t)n,1000,f.now)==GNSS_RELAY_SESSION);
  assert(gnss_relay_fragment(&f.relay,nonce,f.relay.status.target_epoch-1,1,0,(uint16_t)n,p,(uint8_t)n,1000,f.now)==GNSS_RELAY_EPOCH);
  queue(&f,p,n,1);uint32_t old=f.relay.status.target_epoch;
  gnss_relay_observe(&f.relay,0,0xff,0xff,0,0,++f.now,1,2);
  assert(!f.relay.status.target_ready && !f.relay.open && f.relay.status.target_epoch!=old);
  assert(f.relay.status.state==GNSS_RELAY_IDLE);
  prove(&f,0,1);open_session(&f);queue(&f,p,n,1);gnss_relay_service(&f.relay,++f.now,0);
  const uint8_t *owned=f.owned;gnss_relay_close(&f.relay);
  assert(f.relay.status.state==GNSS_RELAY_SENDING && owned==f.relay.frame);
  assert(gnss_relay_open(&f.relay,other,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_BUSY);
  gnss_relay_tx_complete(&f.relay,0,1);gnss_relay_service(&f.relay,++f.now,0);
  assert(gnss_relay_open(&f.relay,nonce,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_SESSION);
  assert(gnss_relay_open(&f.relay,other,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_OK);
  assert(gnss_relay_fragment(&f.relay,nonce,f.relay.status.target_epoch,2,0,(uint16_t)n,p,(uint8_t)n,1000,f.now)==GNSS_RELAY_SESSION);
}
static void test_open_replay_and_immutable_tc(void)
{
  fixture_t f;uint8_t b[16],p[64];size_t n=frame(p,10);memcpy(b,nonce,16);b[15]^=0x42;
  prove(&f,0,1);uint32_t a_epoch=f.relay.status.target_epoch;open_session(&f);
  queue(&f,p,n,7);gnss_relay_service(&f.relay,++f.now,0);
  uint32_t source_epoch=f.relay.status.source_epoch;
  gnss_relay_close(&f.relay);uint32_t b_epoch=f.relay.status.target_epoch;
  assert(b_epoch>a_epoch && f.relay.status.state==GNSS_RELAY_SENDING);
  assert(f.relay.status.frame_target_epoch==a_epoch && f.relay.status.frame_source_epoch==source_epoch);
  assert(!memcmp(f.relay.status.frame_nonce,nonce,16));
  gnss_relay_tx_complete(&f.relay,0,1);gnss_relay_service(&f.relay,++f.now,0);
  assert(f.relay.status.tx_completed==1 && f.relay.status.frame_target_epoch==a_epoch);
  assert(gnss_relay_open(&f.relay,b,moving,b_epoch,f.now)==GNSS_RELAY_OK);
  gnss_relay_close(&f.relay);uint32_t c_epoch=f.relay.status.target_epoch;
  assert(c_epoch>b_epoch);
  assert(gnss_relay_open(&f.relay,nonce,moving,a_epoch,f.now)==GNSS_RELAY_EPOCH);
  assert(!f.relay.open && f.relay.status.target_epoch==c_epoch);
  assert(gnss_relay_fragment(&f.relay,nonce,a_epoch,7,0,(uint16_t)n,p,(uint8_t)n,1000,f.now)==GNSS_RELAY_SESSION);
  uint8_t c[16];memcpy(c,b,16);c[0]^=0x40;
  assert(gnss_relay_open(&f.relay,c,moving,c_epoch,f.now)==GNSS_RELAY_OK);
  assert(gnss_relay_fragment(&f.relay,c,c_epoch,1,0,(uint16_t)n,p,(uint8_t)n,1000,f.now)==GNSS_RELAY_OK);
  /* Identity refresh revokes an in-flight route; its TC retains old identity. */
  gnss_relay_service(&f.relay,++f.now,0);
  gnss_relay_observe(&f.relay,0,0xff,0xff,0,0,++f.now,1,2);
  assert(!f.relay.status.target_ready && !f.relay.open && f.relay.status.frame_target_epoch==c_epoch);
  assert(f.relay.status.frame_source_epoch==1 && !memcmp(f.relay.status.frame_nonce,c,16));
  gnss_relay_tx_complete(&f.relay,0,1);gnss_relay_service(&f.relay,++f.now,1);
  assert(f.relay.status.frame_source_epoch==1 && f.relay.status.frame_target_epoch==c_epoch);
  prove(&f,0,1);f.relay.status.target_epoch=UINT32_MAX;
  assert(gnss_relay_open(&f.relay,nonce,moving,UINT32_MAX,f.now)==GNSS_RELAY_OK);
  gnss_relay_close(&f.relay);assert(f.relay.epoch_exhausted && !f.relay.status.target_ready);
  gnss_relay_service(&f.relay,++f.now,0);assert(!f.relay.status.target_ready);
  assert(gnss_relay_open(&f.relay,b,moving,UINT32_MAX,f.now)==GNSS_RELAY_EPOCH);
}
static int config_send(const uint8_t *p,size_t n,void *user)
{fixture_t *f=user;return gnss_relay_send_config(&f->relay,p,n);}
static void test_shared_config(void)
{
  fixture_t f;gnss_time_config_t c;uint8_t p[1029];size_t n=frame(p,1023);
  prove(&f,0,1);open_session(&f);queue(&f,p,n,1);gnss_relay_service(&f.relay,++f.now,0);
  gnss_time_config_init(&c,config_send,&f,f.now);
  assert(!gnss_relay_config_can_service(&f.relay));
  f.now+=90000;
  if(gnss_relay_config_can_service(&f.relay))gnss_time_config_service(&c,f.now);
  assert(!c.status.tx_started && c.status.state==GNSS_CONFIG_OBSERVING);
  gnss_relay_tx_complete(&f.relay,0,1);gnss_relay_service(&f.relay,f.now,1);
  assert(gnss_relay_config_can_service(&f.relay));gnss_time_config_service(&c,++f.now);
  assert(c.tx_active && c.status.tx_started==1 && f.length==8);
  assert(f.relay.tx_owner==GNSS_RELAY_TX_CONFIG);
  unsigned calls=f.calls;gnss_relay_service(&f.relay,f.now,1);assert(f.calls==calls);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_CONFIG);
  gnss_time_config_tx_complete(&c,1);gnss_time_config_service(&c,++f.now);
  assert(c.awaiting && !c.tx_active && c.status.state!=GNSS_CONFIG_FAULT);
  gnss_relay_service(&f.relay,++f.now,1);assert(f.calls==calls);
  /* A discovery has a semantic RX wait after physical TC; config stays gated. */
  init(&f);gnss_relay_service(&f.relay,f.now,0);gnss_relay_tx_complete(&f.relay,0,1);
  gnss_relay_service(&f.relay,++f.now,1);assert(!gnss_relay_config_can_service(&f.relay));
  f.now+=GNSS_RELAY_RESPONSE_US+1;gnss_relay_service(&f.relay,f.now,1);
  assert(gnss_relay_config_can_service(&f.relay));
}
static void test_tx_failure_and_retention(void)
{
  fixture_t f;uint8_t p[64];size_t n=frame(p,10);prove(&f,0,1);open_session(&f);queue(&f,p,n,1);
  f.reject=1;gnss_relay_service(&f.relay,++f.now,0);
  assert(f.relay.status.tx_failed==1 && !f.relay.open && !f.relay.tx_owner);
  prove(&f,0,1);open_session(&f);queue(&f,p,n,1);gnss_relay_service(&f.relay,++f.now,0);
  const uint8_t *owned=f.owned;uint8_t snapshot[64];memcpy(snapshot,owned,n);
  f.now+=GNSS_RELAY_TX_US+1;gnss_relay_service(&f.relay,f.now,0);
  assert(f.relay.stalled && f.relay.tx_owner==GNSS_RELAY_TX_RTCM);
  assert(f.relay.status.tx_failed==1 && !f.relay.open && !memcmp(snapshot,owned,n));
  assert(!gnss_relay_config_can_service(&f.relay));
  gnss_relay_tx_complete(&f.relay,0,0);
  gnss_relay_tx_complete(&f.relay,0,1); /* late TC cannot overwrite abort error */
  gnss_relay_service(&f.relay,++f.now,0);
  assert(!f.relay.stalled && !f.relay.tx_owner && f.relay.status.tx_completed==0);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_NONE);
  prove(&f,0,1);open_session(&f);queue(&f,p,n,1);
  f.relay.deadline_us=f.now+100;gnss_relay_service(&f.relay,++f.now,0);
  assert(f.relay.status.expired==1 && f.relay.status.tx_started==0);
}
static void make_pvt(uint8_t p[92],uint32_t tow)
{
  memset(p,0,92);put32(p,tow);p[4]=0xea;p[5]=7;p[6]=10;p[7]=23;
  p[8]=14;p[9]=25;p[10]=30;p[11]=7;p[20]=3;p[21]=0x83;p[23]=22;
  put32(p+24,(uint32_t)-1234567890);put32(p+28,312345678);
  put32(p+32,123456);put32(p+36,100111);put32(p+40,12);put32(p+44,20);
}
static void gga_checksum(const char *s)
{
  assert(s[0]=='$');unsigned sum=0;size_t i=1;
  for(;s[i]!='*';i++){assert(s[i]);sum^=(unsigned char)s[i];}
  char hex[3];snprintf(hex,sizeof(hex),"%02X",sum);assert(s[i+1]==hex[0] && s[i+2]==hex[1]);
}
static void test_gga(void)
{
  fixture_t f;uint8_t p[92];char out[128];uint32_t tow;uint64_t receipt;
  prove(&f,0,1);make_pvt(p,100000);
  gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  assert(gnss_relay_gga(&f.relay,f.now,out,sizeof(out),&tow,&receipt)>0);
  assert(tow==100000 && receipt==f.now);gga_checksum(out);
  assert(strstr(out,"142530.00,3114.0740680,N,12327.4073400,W,4,22,,100.111,M,23.345,M,,"));
  f.now+=1000000;gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  assert(gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,&receipt)>0 && receipt==f.now-1000000);
  assert(!gnss_relay_gga(&f.relay,f.now+500001,out,sizeof(out),0,0));
  p[21]=0;gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  assert(!gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,0));
  p[21]=0x83;gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  assert(!gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,0));
  put32(p,101000);put32(p+16,(uint32_t)-10000000);
  gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  assert(gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,0)>0 && strstr(out,"142529.99,"));
  for(unsigned mode=0;mode<8;mode++) {
    make_pvt(p,102000+mode*1000);
    if(mode==0)p[11]=3;
    if(mode==1)p[20]=5;
    if(mode==2)p[78]=1;
    if(mode==3)p[21]=0xc3;
    if(mode==4)p[8]=24;
    if(mode==5)p[10]=60;
    if(mode==6)p[6]=13;
    if(mode==7)put32(p+28,900000001);
    gnss_relay_observe(&f.relay,0,1,7,p,92,++f.now,1,1);
    assert(!gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,0));
  }
  make_pvt(p,112000);gnss_relay_observe(&f.relay,1,1,7,p,92,f.now,1,1);
  assert(!gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,0)); /* never other receiver */
  make_pvt(p,113000);put32(p+36,0x80000000U);put32(p+32,0x7fffffffU);
  gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  assert(gnss_relay_gga(&f.relay,f.now,out,sizeof(out),0,0)>0);
  assert(strstr(out,"-2147483.648,M,4294967.295,M,,"));gga_checksum(out);
}
static void test_expiry_clock_and_fixed_capacity(void)
{
  fixture_t f;prove(&f,0,1);open_session(&f);
  uint32_t epoch=f.relay.status.target_epoch;
  assert(!gnss_relay_status(&f.relay,f.now+GNSS_RELAY_PROOF_TTL_US+1).target_ready);
  assert(!f.relay.open && f.relay.status.target_epoch!=epoch);
  prove(&f,0,1);open_session(&f);gnss_relay_service(&f.relay,f.now-1,0);
  assert(!f.relay.open && !f.relay.status.target_ready);
  assert(sizeof(f.relay.frame)==1029 && sizeof(f.relay.control)==40);
  printf("relay_size=%zu receiver_size=%zu max_frame_uart_us=89323\n",sizeof(f.relay),sizeof(f.relay.receiver[0]));
}
static void test_counter_exhaustion(void)
{
  fixture_t f;uint8_t p[64];size_t n=frame(p,10);prove(&f,0,1);open_session(&f);
  f.relay.status.fragments=UINT32_MAX;f.relay.status.duplicates=UINT32_MAX;
  queue(&f,p,n,UINT32_MAX);
  assert(f.relay.status.fragments==UINT32_MAX);
  assert(fragment(&f,UINT32_MAX,0,(uint16_t)n,p,(uint8_t)n,1000)==GNSS_RELAY_DUPLICATE);
  assert(f.relay.status.duplicates==UINT32_MAX);
  gnss_relay_service(&f.relay,++f.now,0);gnss_relay_tx_complete(&f.relay,0,1);
  gnss_relay_service(&f.relay,++f.now,0);
  assert(fragment(&f,0,0,(uint16_t)n,p,(uint8_t)n,1000)==GNSS_RELAY_ORDER);
  /* Proof sequence must never wrap and identify an old configuration proof. */
  prove(&f,0,1);open_session(&f);f.relay.receiver[0].proof_sequence=UINT32_MAX;
  f.relay.receiver[0].next_query_us=f.now;
  gnss_relay_service(&f.relay,++f.now,0);
  for(unsigned i=0;i<3;i++)reply(&f,0,1);
  assert(f.relay.receiver[0].proof_sequence==UINT32_MAX);
  assert(!f.relay.receiver[0].proof_valid && !f.relay.status.target_ready && !f.relay.open);
  /* Near extended-counter exhaustion, deadlines saturate rather than wrap. */
  init(&f);gnss_relay_observe(&f.relay,0,0xff,0xff,0,0,UINT64_MAX-10,1,2);
  assert(f.relay.receiver[0].quiet_until_us==UINT64_MAX);
}
static void test_session_idle_lease(void)
{
  fixture_t f;uint8_t p[128],next_nonce[16];size_t n=frame(p,100);
  memcpy(next_nonce,nonce,16);next_nonce[15]^=0x6d;
  prove(&f,0,1);open_session(&f);
  uint64_t opened=f.now;uint32_t epoch=f.relay.status.target_epoch;
  f.now=opened+2000000;
  assert(gnss_relay_open(&f.relay,nonce,moving,epoch,f.now)==GNSS_RELAY_OK);
  assert(f.relay.session_progress_us==opened); /* duplicate OPEN is not keepalive */
  assert(gnss_relay_status(&f.relay,opened+GNSS_RELAY_SESSION_IDLE_US-1).credit_bytes==64);
  gnss_relay_status_t status=gnss_relay_status(&f.relay,opened+GNSS_RELAY_SESSION_IDLE_US);
  assert(!f.relay.open && status.session_expired==1 && status.target_epoch>epoch);
  assert(gnss_relay_open(&f.relay,next_nonce,moving,status.target_epoch,opened+GNSS_RELAY_SESSION_IDLE_US)==GNSS_RELAY_OK);
  /* A new forward fragment refreshes; duplicate/wrong-session/wrong-offset
   * and invalid complete CRC do not create progress. */
  prove(&f,0,1);open_session(&f);opened=f.now;
  f.now=opened+2000000;assert(fragment(&f,1,0,(uint16_t)n,p,64,1000)==GNSS_RELAY_OK);
  uint64_t progress=f.relay.session_progress_us;
  f.now+=500000;assert(fragment(&f,1,0,(uint16_t)n,p,64,1000)==GNSS_RELAY_DUPLICATE);
  assert(fragment(&f,1,90,(uint16_t)n,p+90,16,1000)==GNSS_RELAY_ORDER);
  assert(gnss_relay_fragment(&f.relay,next_nonce,epoch,1,64,(uint16_t)n,p+64,42,1000,f.now)==GNSS_RELAY_SESSION);
  assert(f.relay.session_progress_us==progress);
  f.now+=100;assert(fragment(&f,1,64,(uint16_t)n,p+64,42,1000)==GNSS_RELAY_OK);
  progress=f.now;assert(f.relay.session_progress_us==progress);
  gnss_relay_service(&f.relay,++f.now,0);assert(f.relay.status.state==GNSS_RELAY_SENDING);
  /* Same OPEN while SENDING remains idempotent and cannot change watermark. */
  assert(gnss_relay_open(&f.relay,nonce,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_OK);
  assert(f.relay.session_progress_us==progress && f.relay.last_frame_id==1);
  gnss_relay_tx_complete(&f.relay,0,1);f.now+=1000;gnss_relay_service(&f.relay,f.now,0);
  assert(f.relay.session_progress_us==f.now); /* genuine first TC refreshes once */
  progress=f.now;gnss_relay_tx_complete(&f.relay,0,1);
  gnss_relay_service(&f.relay,++f.now,0);assert(f.relay.session_progress_us==progress);
  n=frame(p,10);p[n-1]^=1;f.now+=1000;
  assert(fragment(&f,2,0,(uint16_t)n,p,(uint8_t)n,1000)==GNSS_RELAY_CRC);
  assert(f.relay.session_progress_us==progress);
  /* Every observation/API must expire before deciding whether old traffic is
   * valid; a late old TC never revives the retired session or releases early. */
  for(unsigned entry=0;entry<4;entry++) {
    prove(&f,0,1);open_session(&f);epoch=f.relay.status.target_epoch;opened=f.now;
    f.now=opened+GNSS_RELAY_SESSION_IDLE_US;
    if(entry==0)gnss_relay_observe(&f.relay,0,1,3,0,0,f.now,1,1);
    if(entry==1)assert(gnss_relay_open(&f.relay,nonce,moving,epoch,f.now)==GNSS_RELAY_EPOCH);
    if(entry==2)assert(fragment(&f,1,0,6,p,6,1000)==GNSS_RELAY_SESSION);
    if(entry==3)gnss_relay_service(&f.relay,f.now,1);
    assert(!f.relay.open && f.relay.status.target_epoch>epoch && f.relay.status.session_expired==1);
  }
  prove(&f,0,1);open_session(&f);n=frame(p,10);queue(&f,p,n,7);
  gnss_relay_service(&f.relay,++f.now,0);epoch=f.relay.status.frame_target_epoch;
  const uint8_t *owned=f.owned;uint8_t original[64];memcpy(original,owned,n);
  f.now=f.relay.session_progress_us+GNSS_RELAY_SESSION_IDLE_US;
  gnss_relay_status(&f.relay,f.now);
  assert(!f.relay.open && f.relay.status.state==GNSS_RELAY_SENDING && !memcmp(owned,original,n));
  assert(f.relay.status.frame_target_epoch==epoch && f.relay.status.target_epoch>epoch);
  assert(gnss_relay_open(&f.relay,next_nonce,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_BUSY);
  progress=f.relay.session_progress_us;gnss_relay_tx_complete(&f.relay,0,1);
  gnss_relay_service(&f.relay,f.now,1);
  assert(!f.relay.open && f.relay.session_progress_us==progress);
  assert(f.relay.status.frame_target_epoch==epoch && !memcmp(f.relay.status.frame_nonce,nonce,16));
  assert(gnss_relay_open(&f.relay,next_nonce,moving,f.relay.status.target_epoch,f.now)==GNSS_RELAY_OK);
}
static uint32_t random_state=0x19b82a61U;
static uint32_t random32(void)
{random_state^=random_state<<13;random_state^=random_state>>17;random_state^=random_state<<5;return random_state;}
static void test_all_rtcm_lengths_and_bounded_random(void)
{
  uint8_t p[1029];fixture_t f;
  for(unsigned payload=0;payload<=1023;payload++) {
    prove(&f,0,1);open_session(&f);unsigned total=(unsigned)frame(p,payload);
    for(unsigned at=0;at<total;) {
      unsigned remaining=total-at;uint8_t n=(uint8_t)(1U+random32()%64U);
      if(n>remaining)n=(uint8_t)remaining;
      assert(fragment(&f,1,(uint16_t)at,(uint16_t)total,p+at,n,1000)==GNSS_RELAY_OK);
      uint64_t deadline=f.relay.deadline_us;
      if(random32()&1U) {
        assert(fragment(&f,1,(uint16_t)at,(uint16_t)total,p+at,n,1000)==GNSS_RELAY_DUPLICATE);
        assert(f.relay.deadline_us==deadline);
      }
      at+=n;f.now+=10;
    }
    gnss_relay_service(&f.relay,++f.now,0);
    assert(f.length==total && !memcmp(f.last,p,total));
    gnss_relay_tx_complete(&f.relay,0,1);
    gnss_relay_service(&f.relay,++f.now,0);assert(f.relay.status.tx_completed==1);
  }
  /* Malformed real production observer/admission paths, fixed seed and fixed
   * operation count. No random object-byte corruption or device dependencies. */
  prove(&f,0,1);open_session(&f);
  for(unsigned iteration=0;iteration<20000;iteration++) {
    unsigned n=random32()%sizeof(p);for(unsigned i=0;i<n;i++)p[i]=(uint8_t)random32();
    uint8_t source=(uint8_t)(random32()%4);
    gnss_relay_observe(&f.relay,source,(uint8_t)random32(),(uint8_t)random32(),p,
      (uint16_t)n,f.now,(uint8_t)(random32()&1),1);
    (void)gnss_relay_fragment(&f.relay,nonce,f.relay.status.target_epoch,iteration,
      (uint16_t)random32(),(uint16_t)random32(),p,(uint8_t)random32(),
      (uint16_t)random32(),f.now);
    assert(f.relay.used<=1029 && f.relay.total<=1029);
  }
  puts("1024 valid RTCM lengths + 20000 bounded malformed operations passed");
}
static void test_audit_timeout_preserves_only_unexpired_proof(void)
{
  fixture_t f;prove(&f,0,1);uint32_t epoch=f.relay.status.target_epoch;
  uint64_t verified=f.relay.receiver[0].verified_us;
  f.now+=GNSS_RELAY_RECHECK_US;
  gnss_relay_service(&f.relay,f.now,0);
  uint8_t source=f.source;uint64_t original=f.relay.receiver[source].verified_us;
  assert(gnss_relay_tx_complete(&f.relay,source,1)==GNSS_RELAY_TX_DISCOVERY);
  f.now+=GNSS_RELAY_RESPONSE_US+1;gnss_relay_service(&f.relay,f.now,1);
  assert(f.relay.receiver[source].timeouts==1 && f.relay.receiver[source].proof_valid);
  assert(f.relay.receiver[source].verified_us==original);
  assert(gnss_relay_status(&f.relay,f.now).target_ready && f.relay.status.target_epoch==epoch);
  assert(f.relay.receiver[source].last_timeout_stage==0);
  f.now+=GNSS_RELAY_RETRY_US;gnss_relay_service(&f.relay,f.now,0);
  for(unsigned i=0;i<6;i++)reply(&f,0,1);
  assert(f.relay.status.target_ready && f.relay.status.target_epoch==epoch);
  assert(f.relay.receiver[0].verified_us>verified);
  /* No reply may extend the original TTL, regardless of retries. */
  prove(&f,0,1);verified=f.relay.receiver[0].verified_us;
  for(unsigned i=0;i<10;i++) {
    f.now+=750001;gnss_relay_service(&f.relay,f.now,0);
    if(f.relay.tx_owner==GNSS_RELAY_TX_DISCOVERY)
      (void)gnss_relay_tx_complete(&f.relay,f.relay.tx_source,1);
  }
  assert(f.now>verified+GNSS_RELAY_PROOF_TTL_US);
  assert(!gnss_relay_status(&f.relay,f.now).target_ready);
  assert(f.relay.receiver[0].verified_us==verified);
  /* A malformed mandatory MON response still revokes before TTL. */
  prove(&f,0,1);f.relay.receiver[f.relay.discovery_source].stage=1;
  f.now+=GNSS_RELAY_RECHECK_US;gnss_relay_service(&f.relay,f.now,0);
  uint8_t bad[8]={0};source=f.source;
  gnss_relay_observe(&f.relay,source,0x0a,0x36,bad,sizeof(bad),f.now,1,1);
  assert(!f.relay.receiver[source].proof_valid && !f.relay.status.target_ready);
}
static void test_rtcm_during_discovery_response(void)
{
  const unsigned target=0;
  for(unsigned source=0;source<2;source++)
  for(unsigned malformed=0;malformed<2;malformed++) {
    fixture_t f;uint8_t p[1029],answer[48];size_t n=frame(p,1023);
    prove(&f,target,1);open_session(&f);queue(&f,p,n,1);
    uint64_t deadline=f.relay.deadline_us,verified=f.relay.receiver[source].verified_us;
    f.relay.discovery_source=(uint8_t)source;f.relay.receiver[source].next_query_us=f.now;
    f.relay.receiver[source].stage=1;mon(answer,1);
    unsigned calls=f.calls;gnss_relay_service(&f.relay,++f.now,0);
    assert(f.relay.tx_owner==GNSS_RELAY_TX_DISCOVERY && f.source==source);
    assert(f.relay.status.state==GNSS_RELAY_QUEUED && f.calls==calls+1);
    /* No TX overlap before real poll TC, even on the other physical UART. */
    gnss_relay_service(&f.relay,++f.now,0);assert(f.calls==calls+1);
    assert(gnss_relay_tx_complete(&f.relay,(uint8_t)source,1)==GNSS_RELAY_TX_DISCOVERY);
    gnss_relay_service(&f.relay,++f.now,1);assert(f.calls==calls+1);
    assert(f.relay.receiver[source].awaiting);
    gnss_relay_service(&f.relay,++f.now,0);
    assert(f.relay.tx_owner==GNSS_RELAY_TX_RTCM && f.source==target);
    assert(f.calls==calls+2 && !memcmp(f.last,p,n) && f.owned==f.relay.frame);
    assert(f.relay.deadline_us==deadline && f.relay.receiver[source].verified_us==verified);
    if(malformed) {
      answer[0]=1; /* malformed mandatory MON revokes proof, physical TX retains frame */
      gnss_relay_observe(&f.relay,(uint8_t)source,0x0a,0x36,answer,48,++f.now,1,1);
      assert(!f.relay.status.target_ready && !f.relay.open);
      assert(f.relay.tx_owner==GNSS_RELAY_TX_RTCM && f.relay.status.state==GNSS_RELAY_SENDING);
      assert(f.owned==f.relay.frame && !memcmp(f.owned,p,n));
      gnss_relay_service(&f.relay,++f.now,0);assert(f.calls==calls+2);
      assert(gnss_relay_tx_complete(&f.relay,(uint8_t)target,1)==GNSS_RELAY_TX_RTCM);
      gnss_relay_service(&f.relay,++f.now,1);
      assert(f.relay.tx_owner==GNSS_RELAY_TX_NONE && !f.relay.open);
      continue;
    }
    /* A valid RX reply while RTCM owns TX advances only the read-only audit. */
    gnss_relay_observe(&f.relay,(uint8_t)source,0x0a,0x36,answer,48,++f.now,1,1);
    assert(!f.relay.receiver[source].awaiting && f.relay.receiver[source].stage==2);
    gnss_relay_service(&f.relay,++f.now,0);assert(f.calls==calls+2);
    assert(gnss_relay_tx_complete(&f.relay,(uint8_t)target,1)==GNSS_RELAY_TX_RTCM);
    f.now+=90000;gnss_relay_service(&f.relay,f.now,0);
    assert(f.relay.status.tx_completed==1 && f.relay.status.completed_frame_id==1);
    assert(f.relay.tx_owner==GNSS_RELAY_TX_DISCOVERY); /* audit keeps priority */
  }
  /* Pending RX cannot extend the identity proof or permit a stale target TX. */
  fixture_t f;uint8_t p[20];size_t n=frame(p,5);prove(&f,0,1);open_session(&f);
  uint64_t verified=f.relay.receiver[0].verified_us;
  f.now=verified+GNSS_RELAY_PROOF_TTL_US-100;
  f.relay.session_progress_us=f.now; /* independent fresh relay lease */
  queue(&f,p,n,1);
  f.relay.receiver[0].awaiting=1;f.relay.receiver[0].query_us=f.now;
  unsigned calls=f.calls;f.now=verified+GNSS_RELAY_PROOF_TTL_US+1;
  gnss_relay_service(&f.relay,f.now,0);
  assert(!f.relay.status.target_ready && f.relay.status.tx_started==0 && f.calls==calls);
}
static void test_sequenced_host_liveness(void)
{
  fixture_t f;uint8_t other[16];memcpy(other,nonce,16);other[0]^=0x55;
  prove(&f,0,1);open_session(&f);
  uint64_t opened=f.now;uint32_t epoch=f.relay.status.target_epoch;
  for(uint32_t id=1;id<=4;id++) {
    f.now=opened+(uint64_t)id*1000000U;
    assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,id,f.now)==GNSS_RELAY_OK);
    assert(f.relay.open && f.relay.session_progress_us==f.now);
  }
  /* Replays/incorrect routing do not create liveness; frame TTL is independent. */
  uint64_t progress=f.now;f.relay.deadline_us=progress+100;
  f.now+=500000;
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,4,f.now)==GNSS_RELAY_OK);
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,3,f.now)==GNSS_RELAY_ORDER);
  assert(gnss_relay_keepalive(&f.relay,other,moving,epoch,5,f.now)==GNSS_RELAY_SESSION);
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch+1,5,f.now)==GNSS_RELAY_EPOCH);
  assert(gnss_relay_keepalive(&f.relay,nonce,rover,epoch,4,f.now)==GNSS_RELAY_OK); /* UID ignored, duplicate does not renew */
  assert(f.relay.session_progress_us==progress && f.relay.deadline_us==progress+100);
  /* Identity proof still expires at 6s despite continued host heartbeat. */
  f.now=opened+GNSS_RELAY_PROOF_TTL_US+1;
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,5,f.now)!=GNSS_RELAY_OK);
  assert(!f.relay.open && !f.relay.status.target_ready);
  /* Boundary and retired nonce cannot be revived by a fresh heartbeat ID. */
  prove(&f,0,1);open_session(&f);opened=f.now;epoch=f.relay.status.target_epoch;
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,1,opened+GNSS_RELAY_SESSION_IDLE_US)==GNSS_RELAY_SESSION);
  assert(!f.relay.open && f.relay.status.target_epoch>epoch);
  /* Liveness never renews an RTCM first-byte deadline. */
  uint8_t packet[128];size_t length=frame(packet,100);
  prove(&f,0,1);open_session(&f);opened=f.now;epoch=f.relay.status.target_epoch;
  queue(&f,packet,length,1);assert(f.relay.status.state==GNSS_RELAY_QUEUED);
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,1,opened+900000)==GNSS_RELAY_OK);
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,2,opened+1000000)==GNSS_RELAY_OK);
  gnss_relay_status_t expired=gnss_relay_status(&f.relay,opened+1000000);
  assert(expired.expired==1 && expired.state==GNSS_RELAY_IDLE && f.relay.open);
  /* IDs exhaust rather than wrapping, and reordering never refreshes. */
  uint64_t renewed=opened+1000000;
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,UINT32_MAX,renewed+100)==GNSS_RELAY_OK);
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,0,renewed+200)==GNSS_RELAY_SESSION);
  assert(gnss_relay_keepalive(&f.relay,nonce,moving,epoch,1,renewed+200)==GNSS_RELAY_ORDER);
  assert(f.relay.last_heartbeat_id==UINT32_MAX && f.relay.session_progress_us==renewed+100);
}
static void obs_idle(fixture_t *f)
{
  /* Test fixture supplies fresh existing production identity/config proof;
   * no discovery response is forged as observation evidence. */
  f->relay.receiver[0].verified_us=f->now;f->relay.receiver[1].verified_us=f->now;
  f->relay.receiver[0].next_query_us=f->now+1000000000;
  f->relay.receiver[1].next_query_us=f->now+1000000000;
  f->relay.receiver[0].audit_next_us=f->now+1000000000;
  f->relay.receiver[1].audit_next_us=f->now+1000000000;
}
static void obs_service(fixture_t *f)
{obs_idle(f);gnss_relay_service(&f->relay,f->now,0);}
static void obs_setup(fixture_t *f)
{
  prove(f,0,1);
  /* Existing prove fixture's B receiver UART2 must fail this exact UART1
   * key allowlist; use a separately verified UART1 configuration here. */
  f->relay.receiver[1].receiver_uart=1;f->relay.receiver[1].ubx_input=1;
  f->relay.receiver[1].ubx_output=1;
  gnss_relay_rtcm_observation_arm(&f->relay);obs_service(f);
  assert(f->relay.rtcm_observation.state==GNSS_RTCM_OBS_BASELINE);
  assert(f->source==1 && f->length==16 && f->last[3]==0x8b);
}
static void obs_finish_tx(fixture_t *f)
{
  assert(f->relay.tx_owner==GNSS_RELAY_TX_OBSERVE);
  assert(gnss_relay_tx_complete(&f->relay,1,1)==GNSS_RELAY_TX_OBSERVE);
  obs_service(f);
}
static void obs_value(fixture_t *f,uint8_t value)
{
  uint8_t p[9]={1,0,0,0,0x69,2,0x91,0x20,0};p[8]=value;
  gnss_relay_observe(&f->relay,1,6,0x8b,p,9,f->now,1,1);
}
static void obs_ack(fixture_t *f,uint8_t ack)
{uint8_t p[2]={6,0x8a};gnss_relay_observe(&f->relay,1,5,ack,p,2,f->now,1,1);}
static void obs_start(fixture_t *f)
{
  obs_setup(f);obs_finish_tx(f);obs_value(f,0);obs_service(f);
  assert(f->relay.rtcm_observation.baseline_verified);
  f->now+=GNSS_RTCM_OBSERVE_DELAY_US-1;obs_service(f);
  assert(f->relay.rtcm_observation.state==GNSS_RTCM_OBS_ARMED);
  f->now++;obs_service(f);
  assert(f->source==1 && f->length==17 && f->last[3]==0x8a);
  assert(f->last[6]==0 && f->last[7]==1 && !f->last[8] && !f->last[9]);
  assert(f->last[10]==0x69 && f->last[11]==2 && f->last[12]==0x91 && f->last[13]==0x20 && f->last[14]==1);
  assert(!gnss_relay_config_can_service(&f->relay));
  obs_finish_tx(f);obs_ack(f,1);obs_service(f);
  assert(f->length==16 && f->last[3]==0x8b);obs_finish_tx(f);obs_value(f,1);obs_service(f);
  assert(f->relay.rtcm_observation.state==GNSS_RTCM_OBS_ACTIVE);
}
static void obs_end(fixture_t *f)
{
  assert(f->relay.rtcm_observation.state==GNSS_RTCM_OBS_DISABLE);
  assert(f->source==1 && f->length==17 && f->last[14]==0);
  obs_finish_tx(f);obs_ack(f,1);obs_service(f);obs_finish_tx(f);obs_value(f,0);obs_service(f);
  assert(!f->relay.rtcm_observation.may_be_enabled);
}
static void obs_rx(fixture_t *f,uint8_t flags,uint16_t type,uint16_t station,uint16_t sub)
{
  uint8_t p[8]={2,flags,(uint8_t)sub,(uint8_t)(sub>>8),(uint8_t)station,(uint8_t)(station>>8),(uint8_t)type,(uint8_t)(type>>8)};
  gnss_relay_observe(&f->relay,1,2,0x32,p,8,f->now,1,1);
}
static void test_rtcm_observation(void)
{
  fixture_t f;unsigned before;
  /* Normal init never enables the optional receiver-B RAM observation, even
   * with exact ready proof and elapsed delay/window. Explicit arm tests follow. */
  prove(&f,0,1);
  f.relay.receiver[1].receiver_uart=1;
  before=f.calls;
  for(unsigned i=0;i<4;i++) {
    f.now+=GNSS_RTCM_OBSERVE_DELAY_US+GNSS_RTCM_OBSERVE_WINDOW_US;
    obs_service(&f);
    assert(f.relay.rtcm_observation.state==GNSS_RTCM_OBS_DISABLED);
    assert(!f.relay.rtcm_observation.may_be_enabled && !f.relay.rtcm_observation.baseline_verified);
    assert(f.calls==before);
  }
  obs_start(&f);gnss_rtcm_observation_t *o=&f.relay.rtcm_observation;
  assert(sizeof(*o)<=640 && sizeof(o->slots)/sizeof(o->slots[0])==9);
  obs_rx(&f,4,1074,0,0);obs_rx(&f,2,1074,0,0);obs_rx(&f,0,1074,0,0);
  assert(o->slots[2].seen==3 && o->slots[2].used==1 && o->slots[2].not_used==1 && o->slots[2].unknown==1);
  assert(o->slots[2].first_received_us==f.now && o->slots[2].last_received_us==f.now);
  obs_rx(&f,1,65535,65535,65535);assert(o->crc_failed==1 && !o->other_count);
  obs_rx(&f,6,1074,0,0);obs_rx(&f,0xf8,1074,0,0);assert(o->malformed==2);
  obs_rx(&f,4,4072,0,0);assert(o->slots[8].used==1);
  obs_rx(&f,4,4072,0,1);assert(o->other_count==1 && o->other_sub_type==1 && o->other_used==1 && o->other_first_received_us==f.now);
  obs_rx(&f,4,1074,42,0);assert(o->slots[2].station_changes==1 && o->slots[2].seen==4 && o->slots[2].used==2 && o->slots[2].unknown==1 && o->slots[2].first_ref_station==0 && o->slots[2].ref_station==42);
  o->slots[2].seen=UINT32_MAX;obs_rx(&f,4,1074,42,0);assert(o->slots[2].seen==UINT32_MAX && o->counter_overflows==1);
  uint32_t evidence=f.relay.receiver[1].proof_sequence;
  assert(evidence && f.relay.receiver[1].verified_us<=f.now);
  f.now=o->deadline_us-1;obs_service(&f);assert(o->state==GNSS_RTCM_OBS_ACTIVE);
  f.now++;obs_service(&f);uint32_t received=o->total_received;obs_rx(&f,4,1074,42,0);assert(o->total_received==received);obs_end(&f);
  assert(o->state==GNSS_RTCM_OBS_DONE && o->finished_us==f.now && o->slots[8].used==1);
  unsigned calls=f.calls;gnss_relay_rtcm_observation_arm(&f.relay);obs_service(&f);assert(f.calls==calls);
  /* A-source frames, invalid timestamps, malformed payloads cannot contribute. */
  obs_start(&f);o=&f.relay.rtcm_observation;uint8_t p[8]={2,4,0,0,0,0,0x32,4};
  gnss_relay_observe(&f.relay,0,2,0x32,p,8,f.now,1,1);
  gnss_relay_observe(&f.relay,1,2,0x32,p,8,f.now,0,1);
  gnss_relay_observe(&f.relay,1,2,0x32,p,7,f.now,1,1);assert(!o->slots[2].seen && o->malformed==1);
  /* Enable timeout performs one restore; a restore NAK stays unresolved. */
  obs_setup(&f);obs_finish_tx(&f);obs_value(&f,0);f.now+=GNSS_RTCM_OBSERVE_DELAY_US;obs_service(&f);
  obs_finish_tx(&f);f.now+=GNSS_RELAY_RESPONSE_US+1;obs_service(&f);
  assert(f.relay.rtcm_observation.reason==GNSS_RTCM_OBS_REASON_TIMEOUT);
  obs_end(&f);assert(f.relay.rtcm_observation.state==GNSS_RTCM_OBS_FAILED && !f.relay.rtcm_observation.restore_failures);
  obs_start(&f);o=&f.relay.rtcm_observation;f.now=o->deadline_us;obs_service(&f);obs_finish_tx(&f);obs_ack(&f,0);obs_service(&f);
  assert(o->state==GNSS_RTCM_OBS_FAILED && o->may_be_enabled && o->restore_failures==1);
  /* MCU reset may leave receiver RAM enabled: verify, restore first, then delay. */
  obs_setup(&f);obs_finish_tx(&f);obs_value(&f,1);obs_service(&f);obs_end(&f);
  assert(f.relay.rtcm_observation.state==GNSS_RTCM_OBS_ARMED && f.relay.rtcm_observation.startup_recovered && f.relay.rtcm_observation.baseline_verified);
  /* Losing A ready proof aborts the observation but cannot block B restore. */
  obs_start(&f);o=&f.relay.rtcm_observation;
  f.relay.receiver[0].proof_valid=0;obs_service(&f);
  assert(o->state==GNSS_RTCM_OBS_DISABLE && o->reason==GNSS_RTCM_OBS_REASON_PROOF);
  obs_end(&f);assert(o->state==GNSS_RTCM_OBS_FAILED && !o->may_be_enabled);
  /* Unexpected pre-existing output rate is evidence, not owned config: no write. */
  obs_setup(&f);obs_finish_tx(&f);before=f.calls;obs_value(&f,2);obs_service(&f);
  assert(f.relay.rtcm_observation.state==GNSS_RTCM_OBS_FAILED && f.relay.rtcm_observation.initial_value==2 && f.calls==before);
  /* Source reset cannot send cleanup to a new generation/device. */
  obs_start(&f);o=&f.relay.rtcm_observation;before=f.calls;
  gnss_relay_observe(&f.relay,1,0xff,0xff,0,0,f.now,1,2);obs_service(&f);
  assert(o->state==GNSS_RTCM_OBS_FAILED && o->may_be_enabled && o->restore_failures==1 && f.calls==before);
  /* Only the exact B ACK can advance, and readback must prove requested value. */
  obs_setup(&f);obs_finish_tx(&f);obs_value(&f,0);f.now+=GNSS_RTCM_OBSERVE_DELAY_US;obs_service(&f);obs_finish_tx(&f);
  {uint8_t ack[2]={6,0x8a};gnss_relay_observe(&f.relay,0,5,1,ack,2,f.now,1,1);}
  assert(f.relay.rtcm_observation.state==GNSS_RTCM_OBS_ENABLE && f.relay.rtcm_observation.awaiting);
  obs_ack(&f,1);obs_service(&f);obs_finish_tx(&f);obs_value(&f,0);obs_service(&f);
  assert(f.relay.rtcm_observation.reason==GNSS_RTCM_OBS_REASON_READBACK);obs_end(&f);
  assert(f.relay.rtcm_observation.state==GNSS_RTCM_OBS_FAILED);
  /* A restore readback of 1 is not success, with no repeated write loop. */
  obs_start(&f);o=&f.relay.rtcm_observation;f.now=o->deadline_us;obs_service(&f);obs_finish_tx(&f);obs_ack(&f,1);obs_service(&f);obs_finish_tx(&f);obs_value(&f,1);obs_service(&f);
  assert(o->state==GNSS_RTCM_OBS_FAILED && o->may_be_enabled && o->restore_failures==1);
  before=f.calls;obs_service(&f);assert(f.calls==before);
  /* A late one-key readback cannot revoke an unrelated current proof. */
  f.relay.receiver[1].awaiting=1;f.relay.receiver[1].stage=2;f.relay.receiver[1].query_us=f.now;
  uint32_t proofs=f.relay.receiver[1].proof_sequence;obs_value(&f,0);
  assert(f.relay.receiver[1].proof_valid && f.relay.receiver[1].awaiting && f.relay.receiver[1].proof_sequence==proofs);
  /* Wrong B port or moving-base output role never launches a baseline read. */
  prove(&f,0,1);f.relay.receiver[1].receiver_uart=2;gnss_relay_rtcm_observation_arm(&f.relay);before=f.calls;obs_service(&f);
  assert(f.calls==before && f.relay.rtcm_observation.state==GNSS_RTCM_OBS_ARMED);
  f.relay.receiver[1].receiver_uart=1;f.relay.receiver[1].moving_rate=1;obs_service(&f);assert(f.calls==before);
  puts("B-only RTCM observation lifecycle, restoration and bounded parser passed");
}

int main(void)
{
  test_rtcm_observation();
  test_gpio_roles_without_uid();
  test_identity();test_discovery_validation();test_complete_and_crc();test_fragment_faults();
  test_session_epoch();test_shared_config();test_tx_failure_and_retention();test_gga();
  test_open_replay_and_immutable_tc();
  test_expiry_clock_and_fixed_capacity();test_all_rtcm_lengths_and_bounded_random();
  test_counter_exhaustion();test_session_idle_lease();
  test_sequenced_host_liveness();
  test_audit_timeout_preserves_only_unexpired_proof();test_rtcm_during_discovery_response();puts("16 production relay groups passed");return 0;
}
