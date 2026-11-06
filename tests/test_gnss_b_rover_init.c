#include "gnss_b_rover_init.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Independent installation contract. UART2 baud and RATE come from A, while
 * only B's fixed allowlist may be changed or saved. No TP5/signal/UID keys. */
static const uint32_t key[21]={
  0x40520001U,0x10520005U,0x10730001U,0x10730004U,
  0x10740001U,0x10740002U,0x10740004U,
  0x40530001U,0x10530005U,0x10750004U,0x10760004U,
  0x20030001U,0x20910007U,0x2091008eU,
  0x209102ffU,0x20910300U,0x20910382U,0x20910383U,
  0x30210001U,0x30210002U,0x20210003U
};
static const uint32_t desired[21]={
  115200,1,1,1,1,0,0,460800,1,1,0,0,1,1,0,0,0,0,200,1,0
};
static const uint32_t akey[4]={0x30210001U,0x30210002U,0x20210003U,0x40530001U};
static const uint32_t aval[4]={200,1,0,460800};
static unsigned width(uint32_t k){return k>>28==4U?4U:k>>28==3U?2U:1U;}
static void put(uint8_t *p,uint32_t v,unsigned n)
{for(unsigned i=0;i<n;i++)p[i]=(uint8_t)(v>>(8U*i));}
static uint32_t get(const uint8_t *p,unsigned n)
{uint32_t v=0;for(unsigned i=0;i<n;i++)v|=(uint32_t)p[i]<<(8U*i);return v;}
typedef struct {
  gnss_b_rover_init_t s;uint64_t now;uint32_t baud,receiver_baud,epoch;
  uint8_t pending,source,tx[160];size_t length;
  unsigned sends,writes,rebauds,aborts;
  int configured,saved,absent_a,absent_b,reject,stall,abort_completes;
  int write_nak,corrupt_ram,corrupt_bbr,corrupt_flash,partial_flash,flash_nak,wrong_source;
  int output_port,baud_pending,baud_fail,bad_a_rate,bad_mon;
} mock_t;
static int send_fn(uint8_t source,const uint8_t *p,size_t n,void *user)
{
  mock_t *m=user;m->sends++;
  assert(source<2 && n>=8 && n<=160 && p[0]==0xb5 && p[1]==0x62);
  uint8_t a=0,b=0;for(size_t i=2;i<n-2;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}
  assert(a==p[n-2] && b==p[n-1] && get(p+4,2)==n-8);
  if(source==0) {
    assert(p[2]==6 && p[3]==0x8b && p[7]==0 && n==28);
    for(unsigned i=0;i<4;i++)assert(get(p+10+i*4,4)==akey[i]);
  } else if(p[2]==6) {
    assert(p[3]==0x8b || p[3]==0x8a);
    size_t pos=10;int writing=p[3]==0x8a;
    assert(!writing || p[7]==7);
    for(unsigned i=0;i<21;i++) {
      assert(get(p+pos,4)==key[i]);pos+=4;
      if(writing) {assert(get(p+pos,width(key[i]))==desired[i]);pos+=width(key[i]);}
    }
    assert(pos==n-2);
  } else assert(p[2]==0x0a && p[3]==0x36 && n==8);
  if(m->reject)return 0;
  assert(!m->pending);m->pending=1;m->source=source;m->length=n;memcpy(m->tx,p,n);return 1;
}
static int baud_fn(uint32_t baud,void *user)
{
  mock_t *m=user;assert(baud==38400 || baud==115200);assert(!m->s.tx_active);
  m->rebauds++;
  if(m->baud_fail)return -1;
  if(m->baud_pending)return 0;
  m->baud=baud;m->epoch++;return 1;
}
static int abort_fn(uint8_t source,void *user)
{
  mock_t *m=user;m->aborts++;assert(m->s.tx_active);
  if(m->abort_completes)assert(gnss_b_rover_tx_complete(&m->s,source,0));
  return m->abort_completes;
}
static void begin(mock_t *m,int configured)
{
  memset(m,0,sizeof(*m));m->now=1000000;m->baud=115200;m->epoch=1;
  m->receiver_baud=configured?115200:38400;m->configured=m->saved=configured;
  gnss_b_rover_init(&m->s,send_fn,baud_fn,abort_fn,m,m->now);
}
static void observe(mock_t *m,uint8_t source,uint8_t cls,uint8_t msg,const uint8_t *p,uint16_t n)
{gnss_b_rover_observe(&m->s,source,cls,msg,p,n,m->now,1,source?m->epoch:1);}
static void response(mock_t *m,const uint32_t *ks,const uint32_t *vs,unsigned count,uint8_t layer)
{
  uint8_t p[160]={1,layer,0,0};size_t pos=4;
  /* Return reordered keys, as permitted by VALGET, rather than reproducing
   * the outgoing request ordering. */
  for(unsigned j=count;j>0;j--) {
    unsigned i=j-1;put(p+pos,ks[i],4);pos+=4;
    put(p+pos,vs[i],width(ks[i]));pos+=width(ks[i]);
  }
  observe(m,m->wrong_source?(uint8_t)!m->source:m->source,6,0x8b,p,(uint16_t)pos);
}
static void step(mock_t *m)
{
  gnss_b_rover_service(&m->s,m->now);
  if(m->pending) {
    m->pending=0;
    if(!m->stall)assert(gnss_b_rover_tx_complete(&m->s,m->source,1));
    if(m->source==0) {
      if(!m->absent_a) {
        uint32_t v[4];memcpy(v,aval,sizeof(v));if(m->bad_a_rate)v[0]=20;
        response(m,akey,v,4,0);
      }
    } else if(!m->absent_b && m->baud==m->receiver_baud) {
      if(m->tx[2]==0x0a) {
        uint8_t mon[88]={0};mon[1]=1;mon[2]=(uint8_t)(m->output_port<<2);mon[8]=0;mon[9]=1;
        if(m->bad_mon==1)mon[9]=2;
        if(m->bad_mon==2) {mon[1]=2;mon[49]=1;}
        if(m->bad_mon==3)mon[36]=1;
        if(m->bad_mon==4)mon[2]|=0x80;
        observe(m,1,0x0a,0x36,mon,m->bad_mon==2?88:48);
      } else if(m->tx[3]==0x8a) {
        m->writes++;
        if(m->write_nak) {const uint8_t ack[2]={6,0x8a};observe(m,1,5,0,ack,2);}
        else {m->configured=m->saved=1;m->receiver_baud=115200;}
        /* Deliberately no positive ACK. Switching baud may lose that ACK. */
      } else {
        uint8_t layer=m->tx[7];uint32_t v[21];memcpy(v,desired,sizeof(v));
        if((layer!=0 && !m->saved) || (layer==2 && m->flash_nak)) {
          const uint8_t ack[2]={6,0x8b};observe(m,1,5,0,ack,2);
        } else {
          if(!m->configured)v[0]=m->receiver_baud;
          if(layer==0 && m->corrupt_ram && m->s.write_attempts)v[12]=0;
          if(layer==1 && m->corrupt_bbr && m->s.write_attempts)v[12]=0;
          if(layer==2 && m->corrupt_flash && m->s.write_attempts)v[13]=0;
          response(m,key,v,(layer==2 && m->partial_flash)?20:21,layer);
        }
      }
    }
  }
  m->now+=10000;
}
static void run(mock_t *m)
{
  for(unsigned i=0;i<1000 && (gnss_b_rover_active(&m->s)||gnss_b_rover_blocked(&m->s));i++)step(m);
  assert(!gnss_b_rover_active(&m->s));
}
static void test_good_existing(void)
{
  mock_t m;begin(&m,1);run(&m);
  assert(m.s.state==GNSS_B_INIT_DONE && m.s.reason==0 && m.s.skipped_write);
  assert(m.s.ram_verified && m.s.bbr_verified && m.s.flash_verified && !m.s.write_attempts && !m.writes && !m.rebauds);
  unsigned before=m.sends;for(unsigned i=0;i<1000;i++)step(&m);assert(m.sends==before);
}
static void test_factory_and_lost_ack(void)
{
  mock_t m;begin(&m,0);run(&m);
  assert(m.s.state==GNSS_B_INIT_DONE && !m.s.write_ack && !m.s.write_nak);
  assert(m.s.attempted_38400 && m.rebauds==2 && m.s.baud==115200 && m.baud==115200);
  assert(m.s.write_attempts==1 && m.writes==1 && m.s.ram_verified && m.s.flash_verified);
  assert(m.s.desired[7]==460800 && m.s.desired[18]==200 && m.sends<14);
  /* A later MCU boot with saved receiver config never writes flash again. */
  uint64_t now=m.now;gnss_b_rover_init(&m.s,send_fn,baud_fn,abort_fn,&m,now);run(&m);
  assert(m.s.state==GNSS_B_INIT_DONE && m.s.skipped_write && m.writes==1);
}
static void test_failed_verification_and_nak(void)
{
  for(unsigned which=0;which<6;which++) {
    mock_t m;begin(&m,0);
    if(which==0)m.corrupt_ram=1;
    if(which==1)m.corrupt_flash=1;
    if(which==2)m.write_nak=1;
    if(which==3)m.flash_nak=1;
    if(which==4)m.partial_flash=1;
    if(which==5)m.corrupt_bbr=1;
    run(&m);
    assert(m.s.state==GNSS_B_INIT_FAILED && m.s.reason!=0);
    assert(m.s.write_attempts==1 && m.writes==1 && m.baud==115200);
  }
}
static void test_missing_and_wrong_port(void)
{
  for(unsigned which=0;which<5;which++) {
    mock_t m;begin(&m,1);
    if(which==0)m.absent_a=1;
    if(which==1)m.absent_b=1;
    if(which==2)m.wrong_source=1;
    if(which==3)m.output_port=3;
    if(which==4)m.bad_a_rate=1;
    run(&m);
    assert(m.s.state==GNSS_B_INIT_FAILED && !m.writes && m.baud==115200);
    assert(m.now-1000000<4000000 && m.sends<5);
  }
}
static void test_stream_and_clock(void)
{
  mock_t m;begin(&m,1);step(&m);step(&m);
  assert(m.s.state==GNSS_B_INIT_RAM);
  gnss_b_rover_observe(&m.s,1,0xff,0xff,NULL,0,m.now,0,99);run(&m);
  assert(m.s.reason==GNSS_B_INIT_STREAM && !m.writes);
  begin(&m,1);step(&m);m.now=100;run(&m);
  assert(m.s.reason==GNSS_B_INIT_CLOCK && !m.writes);
}
static void test_tx_ownership(void)
{
  for(unsigned complete=0;complete<2;complete++) {
    mock_t m;begin(&m,1);m.stall=1;m.abort_completes=(int)complete;run(&m);
    assert(m.aborts==1 && m.s.reason==GNSS_B_INIT_TX);
    assert(m.s.state==(complete?GNSS_B_INIT_FAILED:GNSS_B_INIT_STALLED));
    assert(gnss_b_rover_blocked(&m.s)==!complete);
    uint8_t frozen[160];memcpy(frozen,m.s.tx,sizeof(frozen));
    unsigned sends=m.sends;for(unsigned i=0;i<100;i++)step(&m);
    assert(m.sends==sends && !memcmp(frozen,m.s.tx,sizeof(frozen)));
  }
  mock_t m;begin(&m,1);m.reject=1;run(&m);
  assert(m.s.state==GNSS_B_INIT_FAILED && m.s.reason==GNSS_B_INIT_TX && m.sends<=52);
}
static void test_baud_failure(void)
{
  for(unsigned pending=0;pending<2;pending++) {
    mock_t m;begin(&m,0);m.baud_pending=(int)pending;m.baud_fail=!pending;run(&m);
    assert(m.s.state==GNSS_B_INIT_FAILED && m.s.reason==GNSS_B_INIT_BAUD && !m.writes);
  }
}
static void test_late_write_ack(void)
{
  for(unsigned nak=0;nak<2;nak++) {
    mock_t m;begin(&m,0);
    for(unsigned i=0;i<300 && m.s.state!=GNSS_B_INIT_SETTLE;i++)step(&m);
    assert(m.s.state==GNSS_B_INIT_SETTLE && !m.s.awaiting && !m.s.tx_active);
    const uint8_t ack[2]={6,0x8a};observe(&m,0,5,0,ack,2);
    assert(!m.s.write_nak); /* A cannot acknowledge B's write. */
    observe(&m,1,5,nak?0:1,ack,2);run(&m);
    assert(m.writes==1 && m.s.write_attempts==1);
    if(nak)assert(m.s.state==GNSS_B_INIT_FAILED && m.s.write_nak && m.s.reason==GNSS_B_INIT_NAK);
    else assert(m.s.state==GNSS_B_INIT_DONE && m.s.write_ack);
  }
}
static void test_mon_port_contract(void)
{
  for(unsigned bad=1;bad<=4;bad++) {
    mock_t m;begin(&m,1);m.bad_mon=(int)bad;run(&m);
    assert(m.s.state==GNSS_B_INIT_FAILED && !m.writes);
    assert(m.s.reason==(bad==1?GNSS_B_INIT_PORT:GNSS_B_INIT_MALFORMED));
  }
}
int main(void)
{
  test_good_existing();test_factory_and_lost_ack();test_failed_verification_and_nak();
  test_missing_and_wrong_port();test_stream_and_clock();test_tx_ownership();test_baud_failure();
  test_late_write_ack();test_mon_port_contract();
  puts("B rover initialization regression passed");return 0;
}
