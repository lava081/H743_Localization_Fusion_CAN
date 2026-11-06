#include "gnss_time_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct { uint8_t data[32][GNSS_CONFIG_TX_BYTES];size_t sizes[32];unsigned count;int reject; } capture_t;
static capture_t cap;
static int send_frame(const uint8_t *p,size_t n,void *user)
{
  capture_t *v=user;if(v->reject)return 0;assert(v->count<32);assert(n<=GNSS_CONFIG_TX_BYTES);
  memcpy(v->data[v->count],p,n);v->sizes[v->count++]=n;return 1;
}
static void put32(uint8_t *p,uint32_t x)
{for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8U*i));}
static uint32_t get32(const uint8_t *p)
{return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static void init(gnss_time_config_t *c,uint64_t now)
{memset(&cap,0,sizeof(cap));gnss_time_config_init(c,send_frame,&cap,now);}
static uint16_t values(gnss_time_config_t *c,uint8_t *p,int change_grid,uint32_t period)
{
  size_t pos=4;p[0]=1;p[1]=p[2]=p[3]=0;
  for(unsigned i=0;i<c->key_count;i++) {
    const gnss_config_key_t *k=&c->keys[i];uint32_t v=k->desired;
    if(k->key==0x30210001U)v=period;
    if(k->key==0x30210002U)v=1;
    if(k->key==0x40520001U || k->key==0x40530001U)v=115200;
    if(k->key==0x10730001U || k->key==0x10740001U || k->key==0x10750001U || k->key==0x10760001U)v=1;
    if(k->key==0x2005000cU && change_grid)v=0;
    if((k->key==0x20910048U || k->key==0x20910049U || k->key==0x20910061U || k->key==0x20910062U) && period && 1000U%period==0)v=1000U/period;
    put32(p+pos,k->key);pos+=4;
    for(unsigned j=0;j<k->size;j++)p[pos++]=(uint8_t)(v>>(8U*j));
  }
  return (uint16_t)pos;
}
static void reply(gnss_time_config_t *c,uint64_t now,int change_grid,uint32_t period)
{
  uint8_t p[192];uint16_t n=values(c,p,change_grid,period);
  gnss_time_config_tx_complete(c,1);
  gnss_time_config_observe(c,0,6,0x8b,p,n,now,1,c->have_source_epoch?c->status.source_epoch:1);
}
static void tp5_payload(const gnss_time_config_t *c,uint8_t *p,int16_t rf)
{
  memset(p,0,32);p[1]=1;
  p[4]=(uint8_t)c->keys[14].value;p[5]=(uint8_t)(c->keys[14].value>>8);
  p[6]=(uint8_t)rf;p[7]=(uint8_t)((uint16_t)rf>>8);
  put32(p+8,c->keys[2].value);put32(p+12,c->keys[3].value);
  put32(p+16,c->keys[4].value);put32(p+20,c->keys[5].value);put32(p+24,c->keys[15].value);
  put32(p+28,c->keys[6].value|(c->keys[7].value<<1)|(c->keys[8].value<<2)|
    (c->keys[0].value<<3)|(c->keys[1].value<<4)|(c->keys[9].value<<5)|
    (c->keys[10].value<<6)|(c->keys[11].value<<7));
}
static void finish_phase(gnss_time_config_t *c,uint64_t now)
{
  uint8_t p[32];tp5_payload(c,p,0);gnss_time_config_service(c,now);
  gnss_time_config_tx_complete(c,1);
  gnss_time_config_observe(c,0,6,0x31,p,32,now+1,1,c->status.source_epoch);
  gnss_time_config_service(c,now+2);
}
static void reply_delays(gnss_time_config_t *c,uint64_t now,int32_t user,int16_t ant)
{
  uint8_t p[192];uint16_t n=values(c,p,0,1000);size_t pos=4;
  for(unsigned i=0;i<c->key_count;i++) {
    const gnss_config_key_t *k=&c->keys[i];pos+=4;
    if(k->key==0x40050006U)put32(p+pos,(uint32_t)user);
    if(k->key==0x30050001U){p[pos]=(uint8_t)ant;p[pos+1]=(uint8_t)((uint16_t)ant>>8);}
    pos+=k->size;
  }
  gnss_time_config_tx_complete(c,1);
  gnss_time_config_observe(c,0,6,0x8b,p,n,now,1,c->have_source_epoch?c->status.source_epoch:1);
}
static void begin_phase(gnss_time_config_t *c,uint64_t now,int32_t user,int16_t ant)
{
  init(c,now);assert(gnss_time_config_set_port(c,1,123,now));
  gnss_time_config_service(c,now);reply_delays(c,now+1000,user,ant);
  gnss_time_config_service(c,now+1001);assert(c->tx_length==9);
}
static void deliver_phase(gnss_time_config_t *c,uint64_t now,int16_t rf)
{
  uint8_t p[32];tp5_payload(c,p,rf);gnss_time_config_tx_complete(c,1);
  gnss_time_config_observe(c,0,6,0x31,p,32,now,1,c->status.source_epoch);
  gnss_time_config_service(c,now+1);
}
static void ready(gnss_time_config_t *c,uint64_t now,uint8_t port)
{
  init(c,now);assert(gnss_time_config_set_port(c,port,123,now));
  gnss_time_config_service(c,now);reply(c,now+10000,0,1000);
  finish_phase(c,now+10001);assert(c->status.state==GNSS_CONFIG_READY);
}
static void messages(gnss_time_config_t *c,uint64_t now)
{
  uint8_t p[24]={0};
  gnss_time_config_observe(c,0,1,0x20,p,16,now,1,1);
  gnss_time_config_observe(c,0,1,0x26,p,24,now,1,1);
  gnss_time_config_observe(c,0,0x0d,1,p,16,now,1,1);
}
static void check_ubx(const uint8_t *p,size_t n)
{
  assert(p[0]==0xb5 && p[1]==0x62 && (p[2]==6 || p[2]==0x0a));
  assert((size_t)p[4]+((size_t)p[5]<<8)+8U==n);
  uint8_t a=0,b=0;for(size_t i=2;i<n-2;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}
  assert(a==p[n-2] && b==p[n-1]);
}
static void mon_payload(uint8_t *p,unsigned ports,uint8_t output)
{
  memset(p,0,8U+40U*ports);p[1]=(uint8_t)ports;p[2]=(uint8_t)(output<<2);
  p[4]=0;p[5]=1;p[6]=5;p[7]=0xff;
  for(unsigned i=0;i<ports;i++){p[8U+40U*i]=(uint8_t)i;p[9U+40U*i]=1;}
}
static void mon_reply(gnss_time_config_t *c,uint64_t now,uint8_t output,uint32_t epoch)
{
  uint8_t p[88];mon_payload(p,2,output);gnss_time_config_tx_complete(c,1);
  gnss_time_config_observe(c,0,0x0a,0x36,p,sizeof(p),now,1,epoch);
}
static void test_port_and_ram_transaction(void)
{
  gnss_time_config_t c;init(&c,1000);
  gnss_time_config_service(&c,1000);assert(cap.count==1);check_ubx(cap.data[0],cap.sizes[0]);
  assert(cap.sizes[0]==8 && cap.data[0][2]==0x0a && cap.data[0][3]==0x36);
  mon_reply(&c,11000,4,1);assert(c.status.state==GNSS_CONFIG_PORT_REQUIRED);
  gnss_time_config_service(&c,11001);gnss_time_config_service(&c,1000000);assert(cap.count==1);
  assert(!gnss_time_config_set_port(&c,0,1,1000001));assert(!gnss_time_config_set_port(&c,2,0,1000001));
  assert(gnss_time_config_set_port(&c,1,123,1000001));
  gnss_time_config_service(&c,1000001);assert(c.key_count==22);
  reply(&c,1010001,1,1000);assert(c.status.state==GNSS_CONFIG_SETTING);
  gnss_time_config_service(&c,1010002);assert(cap.count==3);
  const uint8_t *set=cap.data[2];check_ubx(set,cap.sizes[2]);
  assert(set[3]==0x8a && set[6]==0 && set[7]==1 && !set[8] && !set[9]);
  assert(cap.sizes[2]==17 && get32(set+10)==0x2005000cU && set[14]==1);
  /* Wrong acknowledgement cannot complete the one outstanding VALSET. */
  uint8_t ack[2]={6,0x8b};gnss_time_config_observe(&c,0,5,1,ack,2,1011000,1,1);
  assert(c.awaiting==2 && c.status.unexpected_acks==1);
  ack[1]=0x8a;gnss_time_config_tx_complete(&c,1);
  gnss_time_config_observe(&c,0,5,1,ack,2,1012000,1,1);
  assert(c.status.state==GNSS_CONFIG_VERIFYING && !c.status.ram_verified);
  gnss_time_config_service(&c,1012001);reply(&c,1022001,0,1000);
  gnss_time_config_service(&c,1022002);assert(c.status.ram_verified && c.status.state==GNSS_CONFIG_READY);
  assert(c.status.port_verified && c.status.tx_path_observed);
  assert(!gnss_time_config_integer_proof(&c,1022002));
  assert(c.status.navigation_period_ms==1000 && c.status.additional_max_bytes_per_second==80);
}
static void test_proof_is_separate_and_expires(void)
{
  gnss_time_config_t c;ready(&c,1000,2);
  assert(!gnss_time_config_delivery_contract(&c,2,0,5000000,10000,1,12000));
  assert(!gnss_time_config_delivery_contract(&c,1,0,5000000,1000000,1,12000));
  assert(!gnss_time_config_delivery_contract(&c,1,0,61000000,10000,1,12000));
  assert(!gnss_time_config_delivery_contract(&c,1,0,5000000,10000,0,12000));
  assert(gnss_time_config_delivery_contract(&c,1,12000,8000000,10000,77,12000));
  assert(!gnss_time_config_integer_proof(&c,12000));messages(&c,13000);
  assert(gnss_time_config_integer_proof(&c,13000));
  gnss_time_config_status_t s=gnss_time_config_status(&c,13000);
  assert(s.required_messages_observed && s.delivery_max_us==10000 && s.delivery_evidence_id==77);
  assert(!gnss_time_config_integer_proof(&c,2013001));
  messages(&c,5013000);gnss_time_config_service(&c,5013000);assert(cap.count==3);
  reply(&c,5023000,0,1000);gnss_time_config_service(&c,5023001);
  assert(gnss_time_config_integer_proof(&c,5023001)); /* readback does not reset message-age origin */
  assert(!gnss_time_config_integer_proof(&c,8000000));
  gnss_time_config_observe(&c,0,0xff,0xff,0,0,5024000,1,2);
  assert(c.status.state==GNSS_CONFIG_FAULT && !gnss_time_config_integer_proof(&c,5024000));
}
static void test_faults_are_bounded(void)
{
  gnss_time_config_t c;init(&c,0);gnss_time_config_service(&c,0);
  gnss_time_config_service(&c,30001);assert(c.status.reason==GNSS_CONFIG_REASON_TX && c.tx_active);
  uint8_t saved[192];memcpy(saved,c.tx,sizeof(saved));
  for(unsigned i=1;i<10;i++)gnss_time_config_service(&c,1000000U*i);
  assert(cap.count==1 && !memcmp(saved,c.tx,sizeof(saved)));
  assert(!gnss_time_config_set_port(&c,1,1,9000001));
  gnss_time_config_tx_complete(&c,1);gnss_time_config_service(&c,9000001);
  assert(gnss_time_config_set_port(&c,1,1,9000002));
  init(&c,0);gnss_time_config_service(&c,0);gnss_time_config_tx_complete(&c,1);
  gnss_time_config_service(&c,1000);gnss_time_config_service(&c,500001);
  assert(c.status.reason==GNSS_CONFIG_REASON_TIMEOUT && c.status.timeouts==1 && cap.count==1);
  gnss_time_config_service(&c,9000000);assert(cap.count==2 && c.tx_length==8);
  init(&c,0);cap.reject=1;gnss_time_config_service(&c,0);
  assert(c.status.reason==GNSS_CONFIG_REASON_TX && c.status.tx_rejected==1);
  init(&c,0);assert(gnss_time_config_set_port(&c,1,1,0));
  gnss_time_config_service(&c,0);uint8_t nak[2]={6,0x8b};
  gnss_time_config_observe(&c,0,5,0,nak,2,1000,1,1);
  assert(c.status.reason==GNSS_CONFIG_REASON_NAK && c.status.naks==1);
}
static void test_strict_readback_and_rate(void)
{
  gnss_time_config_t c;uint8_t p[192];init(&c,0);
  assert(gnss_time_config_set_port(&c,1,1,0));gnss_time_config_service(&c,0);
  uint16_t n=values(&c,p,0,1000);gnss_time_config_tx_complete(&c,1);
  gnss_time_config_observe(&c,1,6,0x8b,p,n,1000,1,1);assert(c.awaiting);
  p[1]=1;gnss_time_config_observe(&c,0,6,0x8b,p,n,1000,1,1);assert(c.status.invalid_responses==1);
  p[1]=0;gnss_time_config_observe(&c,0,6,0x8b,p,n-1,1001,1,1);assert(c.status.invalid_responses==2);
  put32(p+9,c.keys[0].key); /* duplicate key, wrong size/type */
  gnss_time_config_observe(&c,0,6,0x8b,p,n,1002,1,1);assert(c.status.invalid_responses==3);
  init(&c,0);assert(gnss_time_config_set_port(&c,2,1,0));gnss_time_config_service(&c,0);
  reply(&c,1000,0,100);assert(c.status.state==GNSS_CONFIG_READY);
  assert(c.keys[16].desired==10 && c.keys[17].desired==10 && c.keys[18].desired==1);
  assert(c.status.navigation_period_ms==100 && c.status.additional_max_bytes_per_second==296);
  init(&c,0);assert(gnss_time_config_set_port(&c,1,1,0));
  gnss_time_config_service(&c,0);reply(&c,1000,0,333);
  assert(c.status.reason==GNSS_CONFIG_REASON_RATE); /* no navigation-rate change */
  ready(&c,1000,1);gnss_time_config_service(&c,5011000);assert(cap.count==3);
  reply(&c,5021000,1,1000);assert(c.status.reason==GNSS_CONFIG_REASON_READBACK);
}
static void test_mon_discovery(void)
{
  gnss_time_config_t c;uint8_t p[88];init(&c,1000);mon_payload(p,2,3);
  gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),1000,1,1);
  assert(c.status.discovery_unexpected==1 && !c.status.port_verified);
  gnss_time_config_service(&c,1000);assert(cap.count==1 && c.status.discovery_queries==1);
  check_ubx(cap.data[0],cap.sizes[0]);
  const uint8_t poll[8]={0xb5,0x62,0x0a,0x36,0,0,0x40,0xca};
  assert(!memcmp(cap.data[0],poll,sizeof(poll)));
  gnss_time_config_observe(&c,1,0x0a,0x36,p,sizeof(p),2000,1,1);
  assert(!c.status.port_verified); /* F9P_B never qualifies F9P_A. */
  gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),2000,0,1);
  assert(!c.status.port_verified); /* Unclocked observations fail closed. */
  mon_reply(&c,3000,3,1);
  assert(c.status.port_verified && c.status.receiver_uart==2 && !c.status.tx_path_observed);
  assert(c.status.port_evidence_kind==GNSS_CONFIG_PORT_MONCOMMS);
  assert(c.status.discovery_state==GNSS_CONFIG_DISCOVERY_VERIFIED && c.status.discovery_responses==1);
  assert(c.status.discovery_source_epoch==1 && c.status.port_observed_us==3000);
  assert(c.keys[16].key==0x20910049U && !c.status.ram_verified);
  gnss_time_config_service(&c,3001);assert(cap.count==2 && cap.data[1][3]==0x8b);
  reply(&c,13001,0,1000);gnss_time_config_service(&c,13002);
  assert(c.status.tx_path_observed && c.status.ram_verified && !gnss_time_config_integer_proof(&c,13002));
  mon_payload(p,2,2);gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),14000,1,1);
  assert(c.status.receiver_uart==2 && c.status.discovery_unexpected==2);
}
static void test_hpg132_gpio_uart1(void)
{
  gnss_time_config_t c;uint8_t p[48]={0};
  init(&c,0);gnss_time_config_service(&c,0);
  p[1]=1;p[9]=1; /* UART1 0x0100, txErrors=0, no outputPort on HPG1.32 */
  gnss_time_config_tx_complete(&c,1);
  gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),1000,1,1);
  assert(c.status.port_verified && c.status.receiver_uart==1);
  assert(c.status.port_evidence_kind==GNSS_CONFIG_PORT_GPIO_UART1 && !c.status.mon_output_port);
  assert(!c.status.ram_verified && !c.status.tx_path_observed);
  gnss_time_config_service(&c,1001);reply(&c,2001,0,1000);
  assert(c.status.ram_verified && c.status.tx_path_observed);
  init(&c,0);gnss_time_config_service(&c,0);p[9]=3; /* USB only cannot prove UART1 wiring */
  gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),1000,1,1);
  assert(!c.status.port_verified);
}
static void test_mon_malformed_and_unsupported(void)
{
  gnss_time_config_t c;uint8_t p[368];init(&c,0);gnss_time_config_service(&c,0);
  mon_payload(p,2,2);
  gnss_time_config_observe(&c,0,0x0a,0x36,p,7,1000,1,1);
  gnss_time_config_observe(&c,0,0x0a,0x36,p,87,1001,1,1);
  p[1]=0;gnss_time_config_observe(&c,0,0x0a,0x36,p,8,1002,1,1);
  mon_payload(p,9,2);gnss_time_config_observe(&c,0,0x0a,0x36,p,368,1003,1,1);
  mon_payload(p,2,2);p[3]=1;gnss_time_config_observe(&c,0,0x0a,0x36,p,88,1004,1,1);
  p[3]=0;p[2]|=0x80;gnss_time_config_observe(&c,0,0x0a,0x36,p,88,1005,1,1);
  mon_payload(p,2,2);p[36]=1;gnss_time_config_observe(&c,0,0x0a,0x36,p,88,1006,1,1);
  mon_payload(p,2,2);p[48]=p[8];gnss_time_config_observe(&c,0,0x0a,0x36,p,88,1007,1,1);
  assert(c.status.discovery_rejected==8 && c.status.invalid_responses==8 && !c.status.port_verified);
  mon_reply(&c,2000,2,1);assert(c.status.receiver_uart==1 && !c.status.tx_path_observed);
  init(&c,0);gnss_time_config_service(&c,0);mon_payload(p,2,2);p[0]=1;
  gnss_time_config_observe(&c,0,0x0a,0x36,p,88,1000,1,1);
  assert(c.status.state==GNSS_CONFIG_PORT_REQUIRED && c.status.reason==GNSS_CONFIG_REASON_DISCOVERY_UNSUPPORTED);
  init(&c,0);gnss_time_config_service(&c,0);mon_payload(p,2,2);p[2]|=1;
  gnss_time_config_observe(&c,0,0x0a,0x36,p,88,1000,1,1);
  assert(c.status.reason==GNSS_CONFIG_REASON_DISCOVERY_ERRORS && !c.status.port_verified);
  for(uint8_t port=0;port<8;port++)if(port!=0 && port!=2 && port!=3) {
    init(&c,0);gnss_time_config_service(&c,0);mon_reply(&c,1000,port,1);
    assert(c.status.discovery_state==GNSS_CONFIG_DISCOVERY_UNSUPPORTED && !c.status.port_verified);
  }
  init(&c,0);gnss_time_config_service(&c,0);uint8_t nak[2]={0x0a,0x36};
  gnss_time_config_observe(&c,0,5,0,nak,2,1000,1,1);
  assert(c.status.reason==GNSS_CONFIG_REASON_NAK && c.status.state==GNSS_CONFIG_PORT_REQUIRED);
  init(&c,0);gnss_time_config_service(&c,0);gnss_time_config_tx_complete(&c,1);
  gnss_time_config_service(&c,1000);mon_reply(&c,500001,2,1);
  assert(c.status.discovery_unexpected==1 && !c.status.port_verified);
  gnss_time_config_service(&c,500002);
  assert(c.status.discovery_state==GNSS_CONFIG_DISCOVERY_TIMEOUT && c.status.state==GNSS_CONFIG_PORT_REQUIRED);
  gnss_time_config_service(&c,9000000);assert(cap.count==2 && c.tx_length==8);
}
static void test_timeout_recovers_without_stale_proof(void)
{
  gnss_time_config_t c;uint8_t p[88];init(&c,0);
  gnss_time_config_service(&c,0);gnss_time_config_tx_complete(&c,1);
  gnss_time_config_service(&c,GNSS_CONFIG_RESPONSE_US+1);
  uint64_t retry=c.next_action_us;
  assert(c.restart_discovery && !c.status.port_verified && !c.status.ram_verified);
  mon_payload(p,2,2);
  gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),retry-2,1,1);
  uint8_t ack[2]={6,0x8a};
  gnss_time_config_observe(&c,0,5,1,ack,2,retry-1,1,1);
  gnss_time_config_service(&c,retry-1);assert(cap.count==1);
  assert(!c.status.port_verified && !gnss_time_config_integer_proof(&c,retry-1));
  gnss_time_config_service(&c,retry);assert(cap.count==2 && c.tx_length==8);
  mon_reply(&c,retry+1000,2,1);gnss_time_config_service(&c,retry+1001);
  assert(c.status.port_verified && !c.status.ram_verified && c.tx_length>8);
  reply(&c,retry+2000,0,1000);finish_phase(&c,retry+2001);
  assert(c.status.state==GNSS_CONFIG_READY && c.status.ram_verified);
  assert(!gnss_time_config_integer_proof(&c,retry+2003));
  /* Repeated loss is one bounded attempt per response+quiet interval. */
  init(&c,0);gnss_time_config_service(&c,0);
  for(unsigned i=0;i<4;i++) {
    gnss_time_config_tx_complete(&c,1);
    uint64_t timeout=c.sent_us+GNSS_CONFIG_RESPONSE_US+1;
    gnss_time_config_service(&c,timeout);
    assert(cap.count==i+1 && !c.status.port_verified);
    gnss_time_config_service(&c,c.next_action_us);assert(cap.count==i+2);
  }
}
static void test_mon_reconnect_and_buffer_ownership(void)
{
  gnss_time_config_t c;init(&c,0);gnss_time_config_service(&c,0);mon_reply(&c,1000,2,1);
  gnss_time_config_service(&c,1001);assert(cap.count==2 && c.tx_active);
  uint8_t saved[192];memcpy(saved,c.tx,sizeof(saved));
  gnss_time_config_observe(&c,0,0xff,0xff,0,0,2000,1,2);
  assert(!c.status.port_verified && !c.status.tx_path_observed && c.restart_discovery);
  assert(c.status.discovery_state==GNSS_CONFIG_DISCOVERY_STREAM_RESET);
  gnss_time_config_service(&c,3000000);assert(cap.count==2 && c.tx_active && !memcmp(saved,c.tx,sizeof(saved)));
  gnss_time_config_tx_complete(&c,1);gnss_time_config_service(&c,3000001);
  assert(cap.count==3 && cap.sizes[2]==8); /* exactly one discovery in the new epoch */
  uint8_t p[88];mon_payload(p,2,2);
  gnss_time_config_observe(&c,0,0x0a,0x36,p,sizeof(p),3001000,1,1);
  assert(!c.status.port_verified && c.status.source_epoch==2); /* stale epoch cannot roll back */
  mon_reply(&c,3002000,3,2);assert(c.status.receiver_uart==2 && c.status.discovery_source_epoch==2);
  assert(c.status.discovery_queries==2 && !c.status.tx_path_observed);
  gnss_time_config_service(&c,3002001);reply(&c,3012001,0,1000);
  finish_phase(&c,3012002);assert(c.status.ram_verified);
  /* Consecutive resets debounce a new query; no old boot contract survives. */
  gnss_time_config_observe(&c,0,0xff,0xff,0,0,4000000,1,3);
  gnss_time_config_observe(&c,0,0xff,0xff,0,0,5000000,1,4);
  gnss_time_config_service(&c,6000001);assert(cap.count==5);
  gnss_time_config_service(&c,7000000);assert(cap.count==6 && cap.sizes[5]==8);
}
static void test_clock_and_epoch_zero(void)
{
  gnss_time_config_t c;init(&c,1000);gnss_time_config_service(&c,999);
  assert(c.status.reason==GNSS_CONFIG_REASON_CLOCK && !cap.count);
  init(&c,0);uint8_t p[16]={0};gnss_time_config_observe(&c,0,1,0x20,p,16,1000,1,0);
  gnss_time_config_observe(&c,0,1,0x20,p,16,1001,1,1);
  assert(c.status.reason==GNSS_CONFIG_REASON_STREAM);
}
static void test_phase_signed_delays_and_threshold(void)
{
  gnss_time_config_t c;begin_phase(&c,1000,999000,-500);
  check_ubx(c.tx,c.tx_length);assert(c.tx[3]==0x31 && c.tx[6]==0);
  deliver_phase(&c,3000,-500);
  gnss_time_config_phase_t p=gnss_time_config_phase_evidence(&c,3001);
  assert(p.valid && p.nominal_delay_sum_ns==1000000U && p.user_delay_ns==999000);
  assert(p.antenna_delay_ns==-500 && p.rf_group_delay_ns==-500);
  assert(p.flags==0xf7 && p.period_us==1000000 && !p.physical_error_bound_known);
  assert(p.source_epoch==c.status.source_epoch && p.configuration_epoch==c.status.configuration_epoch);
  assert(p.ram_readback_sequence==c.status.readbacks && p.tp5_sequence==1);
  assert(!gnss_time_config_integer_proof(&c,3001)); /* phase config never creates a D contract */
  begin_phase(&c,1000,-999001,500);deliver_phase(&c,3000,500);
  p=gnss_time_config_phase_evidence(&c,3001);
  assert(!p.valid && p.reason==GNSS_CONFIG_PHASE_DELAY && p.nominal_delay_sum_ns==1000001U);
  begin_phase(&c,1000,INT32_MIN,INT16_MIN);deliver_phase(&c,3000,INT16_MIN);
  p=gnss_time_config_phase_evidence(&c,3001);
  assert(!p.valid && p.nominal_delay_sum_ns==2147549184U && p.user_delay_ns==INT32_MIN);
}
static void test_phase_strict_tp5_readback(void)
{
  gnss_time_config_t c;uint8_t p[32];begin_phase(&c,1000,0,50);tp5_payload(&c,p,0);
  gnss_time_config_tx_complete(&c,1);
  gnss_time_config_observe(&c,1,6,0x31,p,32,3000,1,1);assert(!c.status.phase.valid);
  gnss_time_config_observe(&c,0,6,0x31,p,31,3001,1,1);
  p[0]=1;gnss_time_config_observe(&c,0,6,0x31,p,32,3002,1,1);
  p[0]=0;p[2]=1;gnss_time_config_observe(&c,0,6,0x31,p,32,3003,1,1);
  assert(c.status.tp5_rejected==3 && !c.status.phase.valid);
  p[2]=0;gnss_time_config_observe(&c,0,6,0x31,p,32,3004,1,1);
  assert(gnss_time_config_phase_evidence(&c,3004).valid);
  begin_phase(&c,1000,0,50);tp5_payload(&c,p,0);put32(p+12,500000);
  gnss_time_config_tx_complete(&c,1);gnss_time_config_observe(&c,0,6,0x31,p,32,3000,1,1);
  assert(!c.status.phase.valid && c.status.phase.reason==GNSS_CONFIG_PHASE_MISMATCH);
  begin_phase(&c,1000,0,50);tp5_payload(&c,p,0);put32(p+28,0xf7U|(1U<<14));
  gnss_time_config_tx_complete(&c,1);gnss_time_config_observe(&c,0,6,0x31,p,32,3000,1,1);
  assert(c.status.phase.reason==GNSS_CONFIG_PHASE_MISMATCH);
  begin_phase(&c,1000,0,50);tp5_payload(&c,p,0);put32(p+28,0xf7U|(1U<<11));
  gnss_time_config_tx_complete(&c,1);gnss_time_config_observe(&c,0,6,0x31,p,32,3000,1,1);
  assert(c.status.phase.valid && !c.status.phase.physical_error_bound_known); /* ignored FTS-only mode */
  begin_phase(&c,1000,0,50);tp5_payload(&c,p,0);p[1]=2;
  gnss_time_config_tx_complete(&c,1);gnss_time_config_observe(&c,0,6,0x31,p,32,3000,1,1);
  assert(c.status.phase.reason==GNSS_CONFIG_PHASE_UNSUPPORTED);
}
static void test_phase_refresh_without_flapping(void)
{
  gnss_time_config_t c;ready(&c,1000,1);
  uint64_t first=c.status.phase.verified_at_us;uint32_t epoch=c.status.configuration_epoch;
  assert(gnss_time_config_phase_evidence(&c,first+1).valid);
  gnss_time_config_service(&c,5011000); /* next full RAM query, preserve old phase witness */
  assert(gnss_time_config_phase_evidence(&c,5011000).valid);
  reply(&c,5021000,0,1000);gnss_time_config_service(&c,5021001);
  assert(c.status.configuration_epoch==epoch && gnss_time_config_phase_evidence(&c,5021001).valid);
  assert(c.status.phase.verified_at_us==first);
  deliver_phase(&c,5031000,0);
  assert(c.status.phase.tp5_sequence==2 && c.status.phase.verified_at_us==5031000);
  assert(gnss_time_config_phase_evidence(&c,11020999).valid);
  assert(!gnss_time_config_phase_evidence(&c,11021000).valid);
  /* Even a small explicitly observed phase edit changes the configuration epoch. */
  gnss_time_config_service(&c,10021000);reply_delays(&c,10022000,100,0);
  assert(c.status.configuration_epoch==epoch+1 && !c.status.phase.valid);
  gnss_time_config_service(&c,10022001);deliver_phase(&c,10023000,0);
  assert(c.status.phase.valid && c.status.phase.configuration_epoch==epoch+1);
  gnss_time_config_service(&c,15022000);reply_delays(&c,15023000,100,0);
  gnss_time_config_service(&c,15023001);deliver_phase(&c,15024000,1);
  assert(c.status.phase.valid && c.status.phase.configuration_epoch==epoch+2); /* RF-only edit */
  gnss_time_config_observe(&c,0,0xff,0xff,0,0,15025000,1,2);
  assert(!gnss_time_config_phase_evidence(&c,15025000).valid);
}
static void test_phase_failure_stops_seed_only(void)
{
  gnss_time_config_t c;begin_phase(&c,1000,0,0);gnss_time_config_tx_complete(&c,1);
  uint8_t nak[2]={6,0x31};gnss_time_config_observe(&c,0,5,0,nak,2,3000,1,1);
  assert(c.status.state==GNSS_CONFIG_READY && c.status.ram_verified && !c.status.phase.valid);
  assert(c.status.tp5_naks==1 && c.status.phase.reason==GNSS_CONFIG_PHASE_NAK);
  begin_phase(&c,1000,0,0);gnss_time_config_tx_complete(&c,1);
  gnss_time_config_service(&c,3000);gnss_time_config_service(&c,502002);
  assert(c.status.state==GNSS_CONFIG_READY && c.status.ram_verified && c.status.tp5_timeouts==1);
  assert(c.status.phase.reason==GNSS_CONFIG_PHASE_TIMEOUT);
  unsigned before=cap.count;gnss_time_config_service(&c,2000000);
  assert(cap.count==before); /* no busy retry */
  gnss_time_config_service(&c,5002000);assert(cap.count==before+1 && c.tx[3]==0x8b);
}
int main(int argc,char **argv)
{
  if(argc==2 && !strcmp(argv[1],"--vectors")) {
    puts("[");
    for(unsigned port=0;port<3;port++) {
      gnss_time_config_t c;init(&c,0);
      if(port)assert(gnss_time_config_set_port(&c,(uint8_t)port,1,0));
      printf("{\"receiver_uart\":%u,\"keys\":[",port);
      for(unsigned i=0;i<c.key_count;i++) {
        gnss_config_key_t *k=&c.keys[i];
        printf("%s{\"key\":%u,\"size\":%u,\"writable\":%u,\"desired\":%u}",
          i?",":"",k->key,(unsigned)k->size,(unsigned)k->writable,k->desired);
      }
      printf("]}%s\n",port<2?",":"");
    }
    puts("]");return 0;
  }
  test_port_and_ram_transaction();test_proof_is_separate_and_expires();
  test_faults_are_bounded();test_strict_readback_and_rate();test_clock_and_epoch_zero();
  test_mon_discovery();test_mon_malformed_and_unsupported();test_hpg132_gpio_uart1();test_mon_reconnect_and_buffer_ownership();
  test_phase_signed_delays_and_threshold();test_phase_strict_tp5_readback();
  test_phase_refresh_without_flapping();test_phase_failure_stops_seed_only();
  test_timeout_recovers_without_stale_proof();
  puts("gnss_time_config: 13 production-module regression groups passed");return 0;
}
