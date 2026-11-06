#include "boot_maintenance_rx.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define HZ UINT32_C(64000000)
#define CAPACITY 1024U
#define GUARD UINT32_C(491520)
typedef struct {
  boot_maintenance_rx_t rx;
  wire_v3_stream_t stream;
  app_boot_enter_t enter;
  uint8_t boot[16];
  uint32_t consumed,produced,cycles,now;
} fixture_t;
static void sync_parser(fixture_t *f,uint32_t before)
{
  if(f->rx.resyncs!=before) {wire_v3_stream_init(&f->stream);f->stream.discarding=1;}
}
static void anchor(fixture_t *f)
{
  memset(f,0,sizeof(*f));memset(f->boot,7,16);
  app_boot_enter_init(&f->enter);wire_v3_stream_init(&f->stream);
  f->cycles=110;f->now=10;
  uint32_t before=f->rx.resyncs;
  assert(!boot_maintenance_rx_batch(&f->rx,0,&f->consumed,100,110,10,HZ,1,CAPACITY,64));
  sync_parser(f,before);assert(f->rx.anchored && f->rx.guard_cycles==GUARD);
}
static size_t packet(uint8_t *bytes,uint8_t kind,uint8_t id,const uint8_t boot[16])
{
  wire_v3_header_t h={.kind=kind,.attempt_sequence=id};memcpy(h.boot_id,boot,16);
  uint8_t payload[WIRE_PAYLOAD_BOOT_ENTER_REQ_BYTES];size_t n=0;
  if(kind==WIRE_KIND_BOOT_ENTER_REQ) {
    wire_payload_boot_enter_req_t p;memset(p.request_nonce,id,16);
    n=wire_schema_encode_boot_enter_req(payload,sizeof(payload),&p);assert(n);
  }
  bytes[0]=0; /* Explicit delimiter establishes a safe boundary after reanchor. */
  size_t encoded=wire_v3_encode(bytes+1,127,&h,payload,n);assert(encoded);
  return encoded+1;
}
static unsigned deliver(fixture_t *f,const uint8_t *bytes,size_t n)
{
  unsigned handled=0;
  while(n) {
    uint16_t part=(uint16_t)(n>64?64:n);uint32_t start=f->consumed;
    f->produced+=part;uint32_t before=f->rx.resyncs;
    uint16_t offered=boot_maintenance_rx_batch(&f->rx,f->produced,&f->consumed,
      f->cycles+100,f->cycles+200,f->now,HZ,1,CAPACITY,64);
    sync_parser(f,before);assert(offered==part);
    assert(boot_maintenance_rx_copy_safe(&f->rx,f->produced,start,&f->consumed,
      f->cycles+210,f->cycles+300,f->now,HZ,1,CAPACITY));
    handled+=boot_maintenance_rx_feed(&f->rx,&f->stream,&f->enter,bytes,part,f->boot,1,f->now);
    f->consumed+=part;f->cycles+=400;bytes+=part;n-=part;
  }
  return handled;
}
typedef struct {wire_v3_header_t header;uint8_t bytes[32];size_t n;} ack_t;
static int send_ack(const wire_v3_header_t *h,const uint8_t *p,size_t n,void *user)
{ack_t *a=user;a->header=*h;a->n=n;assert(n<=sizeof(a->bytes));memcpy(a->bytes,p,n);return 1;}
static void test_real_boot_transaction(void)
{
  fixture_t f;uint8_t bytes[128];anchor(&f);
  size_t n=packet(bytes,WIRE_KIND_PROBE_REQ,1,f.boot);
  assert(!deliver(&f,bytes,n) && !f.enter.pending && f.rx.other_frames==1);
  n=packet(bytes,WIRE_KIND_BOOT_ENTER_REQ,2,f.boot);
  assert(deliver(&f,bytes,n)==1 && f.enter.pending && f.enter.accepted==1);
  assert(!app_boot_enter_take_reset(&f.enter));
  ack_t ack={0};app_boot_enter_service(&f.enter,11,send_ack,&ack);
  assert(f.enter.queued && !app_boot_enter_take_reset(&f.enter));
  wire_v3_frame_t done={.header=ack.header,.payload=ack.bytes,.payload_length=(uint16_t)ack.n};
  done.header.attempt_sequence++;app_boot_enter_completed(&f.enter,&done,1,12);
  assert(!app_boot_enter_take_reset(&f.enter));
  done.header.attempt_sequence--;app_boot_enter_completed(&f.enter,&done,1,13);
  assert(app_boot_enter_take_reset(&f.enter) && !app_boot_enter_take_reset(&f.enter));
  /* Feed cannot reuse the copied-byte ticket. */
  assert(!boot_maintenance_rx_feed(&f.rx,&f.stream,&f.enter,bytes,(uint16_t)n,f.boot,1,14));
  anchor(&f);uint8_t wrong[16];memset(wrong,9,16);
  n=packet(bytes,WIRE_KIND_BOOT_ENTER_REQ,3,wrong);
  assert(deliver(&f,bytes,n)==1 && !f.enter.pending && f.enter.rejected==1);
  anchor(&f);n=packet(bytes,WIRE_KIND_BOOT_ENTER_REQ,4,f.boot);bytes[n-2]^=1;
  assert(!deliver(&f,bytes,n) && !f.enter.pending); /* Real CRC failure. */
}
static void test_batch_faults_and_recovery(void)
{
  for(unsigned fault=0;fault<7;fault++) {
    fixture_t f;anchor(&f);f.produced=48;
    uint32_t before=200,after=210,now=10,hz=HZ;uint8_t valid=1;uint16_t budget=64;
    if(fault==0)valid=0;
    if(fault==1)after=before; /* stopped DWT despite enabled/ready assertion */
    if(fault==2)hz=HZ*2U;
    if(fault==3){before=GUARD+110;after=before+10;}
    if(fault==4)f.produced=CAPACITY;
    if(fault==5)now=18; /* HAL-only auxiliary long gap */
    if(fault==6)budget=65;
    uint32_t resync=f.rx.resyncs;
    assert(!boot_maintenance_rx_batch(&f.rx,f.produced,&f.consumed,before,after,now,hz,valid,CAPACITY,budget));
    assert(f.consumed==f.produced && f.rx.resyncs!=resync && !f.rx.copy_valid);
    sync_parser(&f,resync);
    /* Reanchor to a stable real clock, then a new delimited request recovers. */
    f.cycles=after+100;f.now=now;
    resync=f.rx.resyncs;
    (void)boot_maintenance_rx_batch(&f.rx,f.produced,&f.consumed,f.cycles,f.cycles+10,now,HZ,1,CAPACITY,64);
    sync_parser(&f,resync);f.cycles+=20;
    uint8_t bytes[128];size_t n=packet(bytes,WIRE_KIND_BOOT_ENTER_REQ,(uint8_t)(fault+1),f.boot);
    assert(deliver(&f,bytes,n)==1 && f.enter.pending);
  }
}
static void test_copy_faults_and_wrap(void)
{
  for(unsigned fault=0;fault<6;fault++) {
    fixture_t f;anchor(&f);f.produced=48;
    assert(boot_maintenance_rx_batch(&f.rx,48,&f.consumed,200,210,10,HZ,1,CAPACITY,64)==48);
    uint32_t before=220,after=230,produced=48,hz=HZ,now=10;
    if(fault==0)produced=CAPACITY;
    if(fault==1)after=before+GUARD;
    if(fault==2)hz=HZ*2U;
    if(fault==3)after=before;
    if(fault==4)after=1;
    if(fault==5)produced=47; /* producer reset/regression during private copy */
    uint32_t resync=f.rx.resyncs;
    assert(!boot_maintenance_rx_copy_safe(&f.rx,produced,0,&f.consumed,before,after,now,hz,1,CAPACITY));
    assert(f.consumed==produced && f.rx.resyncs!=resync && !f.rx.copy_valid && !f.enter.pending);
  }
  for(unsigned wrap=0;wrap<3;wrap++) {
    fixture_t f;anchor(&f);
    if(wrap==0)f.rx.last_cycles=UINT32_MAX-100U;
    if(wrap==1)f.rx.last_ms=UINT32_MAX-2U;
    if(wrap==2){f.rx.last_produced=UINT32_MAX-4U;f.consumed=UINT32_MAX-4U;}
    f.produced=48;uint32_t resync=f.rx.resyncs;
    assert(!boot_maintenance_rx_batch(&f.rx,48,&f.consumed,200,210,10,HZ,1,CAPACITY,64));
    assert((f.rx.last_reason&BOOT_MAINT_RX_WRAP) && f.consumed==48);
    sync_parser(&f,resync);f.cycles=220;
    uint8_t bytes[128];size_t n=packet(bytes,WIRE_KIND_BOOT_ENTER_REQ,(uint8_t)(wrap+10),f.boot);
    assert(deliver(&f,bytes,n)==1 && f.enter.pending);
  }
  fixture_t f;anchor(&f);uint32_t resync=f.rx.resyncs;
  boot_maintenance_rx_reset(&f.rx);assert(!f.rx.anchored && f.rx.resyncs!=resync);
}
int main(void)
{
  test_real_boot_transaction();test_batch_faults_and_recovery();test_copy_faults_and_wrap();
  puts("maintenance RX: DWT-only safety, bounded boot-only decode, real ACK/TC/reset and fault recovery passed");
  return 0;
}
