/* Production protocol/h743/v3/h743.proto + USART1 RX planner/stream/adapter.
 * DMA and UART completion are finite mocks; no direct synthetic relay proof. */
#include "gnss_relay_wire.h"
#include "runtime_budget.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifndef HOST_RX_TEST_CAPACITY
#define HOST_RX_TEST_CAPACITY RUNTIME_UART_RX_DMA_BYTES
#endif
static const uint8_t moving[5]={0x5d,0x4c,0xf2,0x49,0x58};
static const uint8_t rover[5]={0x59,0x4c,0x2a,0xcf,0x1c};
static const uint8_t host_nonce[16]={1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
static const uint8_t boot_nonce[16]={31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46};
typedef struct {
  gnss_correction_relay_t relay;gnss_relay_wire_t wire;wire_session_t session;
  wire_v3_stream_t stream;runtime_tx_queue_t queue;
  uint8_t dma[HOST_RX_TEST_CAPACITY],uart_last[1029],uart_source;const uint8_t *uart_owned;
  size_t uart_length;unsigned uart_calls,decoded,acks,completed_acks,ggas,statuses;
  uint32_t produced,consumed,now_ms,overruns,budget_hits,ack_id;
  uint64_t poll_us;
  unsigned report_attempts;uint8_t reject_reports;
  uint8_t seen,hold_queue;uint16_t during_copy;uint64_t now;
  wire_payload_gnss_relay_ack_t ack;wire_payload_gnss_gga_t gga;
  wire_payload_gnss_relay_status_t status;
} fixture_t;
static int uart_send(uint8_t source,const uint8_t *bytes,size_t n,void *user)
{
  fixture_t *f=user;assert(n<=sizeof(f->uart_last));
  f->uart_calls++;f->uart_source=source;f->uart_owned=bytes;f->uart_length=n;
  memcpy(f->uart_last,bytes,n);return 1;
}
static int host_send(uint8_t kind,const uint8_t *bytes,size_t n,uint32_t id,uint8_t transaction,void *user)
{
  fixture_t *f=user;uint8_t wire[WIRE_V3_ENCODED_CAPACITY];
  if(kind==WIRE_KIND_GNSS_RELAY_STATUS || kind==WIRE_KIND_GNSS_GGA) {
    f->report_attempts++;if(f->reject_reports)return 0;
  }
  wire_v3_header_t h=wire_session_header(&f->session,kind,f->now);
  if(transaction)h.attempt_sequence=id;
  size_t count=wire_v3_encode(wire,sizeof(wire),&h,bytes,n);assert(count);
  /* Same normal admission as main.c Relay_Wire_Send; no urgent insertion. */
  int accepted=runtime_tx_push_tagged(&f->queue,wire,count,f->now_ms,0,kind);
  if(!accepted)return 0;
  if(kind==WIRE_KIND_GNSS_RELAY_ACK) {
    assert(transaction && wire_schema_decode_gnss_relay_ack(bytes,n,&f->ack));
    f->acks++;f->ack_id=id;if(f->ack.state==GNSS_RELAY_COMPLETE)f->completed_acks++;
  } else if(kind==WIRE_KIND_GNSS_GGA) {
    assert(!transaction && wire_schema_decode_gnss_gga(bytes,n,&f->gga));f->ggas++;
  } else {
    assert(kind==WIRE_KIND_GNSS_RELAY_STATUS && !transaction);
    assert(wire_schema_decode_gnss_relay_status(bytes,n,&f->status));f->statuses++;
  }
  if(!f->hold_queue){runtime_tx_mark_started(&f->queue);runtime_tx_complete(&f->queue,1);}
  return 1;
}
static void set_time(fixture_t *f,uint32_t ms)
{f->now_ms=ms;f->now=(uint64_t)ms*1000U;}
static void reply(fixture_t *f)
{
  uint8_t p[48]={0},source=f->uart_source,cls=f->uart_last[2];uint16_t n;
  assert(gnss_relay_tx_complete(&f->relay,source,1)==GNSS_RELAY_TX_DISCOVERY);
  if(cls==0x27) {p[0]=1;memcpy(p+4,source?rover:moving,5);n=9;}
  else if(cls==0x0a) {p[1]=1;p[2]=8;p[9]=1;n=48;}
  else {
    assert(cls==6 && f->uart_last[3]==0x8b);p[0]=1;unsigned at=4;
    const uint32_t keys[6]={0x40520001U,
      0x10730001U,0x10730004U,
      0x10740001U,0x10760004U,0x20910300U};
    for(unsigned i=0;i<6;i++) {
      wire_v3_write_u32(p+at,keys[i]);at+=4;
      if(!i){wire_v3_write_u32(p+at,115200);at+=4;}
      else p[at++]=(uint8_t)(i==5?!source:1);
    }
    n=(uint16_t)at;
  }
  gnss_relay_observe(&f->relay,source,cls,f->uart_last[3],p,n,f->now,1,1);
  set_time(f,f->now_ms+1);gnss_relay_service(&f->relay,f->now,0);
}
static void init(fixture_t *f)
{
  memset(f,0,sizeof(*f));set_time(f,1);
  gnss_relay_init(&f->relay,uart_send,f,f->now);
  for(unsigned i=0;i<2;i++)gnss_relay_observe(&f->relay,(uint8_t)i,1,3,0,0,f->now,1,1);
  set_time(f,2001);gnss_relay_service(&f->relay,f->now,0);
  for(unsigned i=0;i<6;i++)reply(f);
  assert(f->uart_calls==6 && gnss_relay_status(&f->relay,f->now).target_ready);
  /* Large valid route generation exercises the maximum protobuf varint. */
  f->relay.status.target_epoch=UINT32_C(0x10000000);
  wire_session_init(&f->session,boot_nonce,1);wire_v3_stream_init(&f->stream);
  runtime_tx_init(&f->queue,f->now_ms);
  gnss_relay_wire_init(&f->wire,&f->relay,&f->session,host_send,f,f->now_ms);
}
static void barrier(fixture_t *f)
{
  wire_session_tx_completed(&f->session,WIRE_KIND_HELLO);
  wire_session_tx_completed(&f->session,WIRE_KIND_CLOCK_REF);assert(!f->session.barrier_pending);
}
static void produce(fixture_t *f,const uint8_t *bytes,size_t n)
{for(size_t i=0;i<n;i++)f->dma[f->produced++%sizeof(f->dma)]=bytes[i];}
static uint32_t poll_rx(fixture_t *f,uint32_t ms)
{
  set_time(f,ms);uint8_t scratch[64];uint32_t old=f->overruns;
  uint32_t n=runtime_rx_batch(f->produced,&f->consumed,(uint64_t)ms*1000U,(uint64_t)ms*1000U,&f->poll_us,&f->seen,
    sizeof(f->dma),sizeof(scratch),&f->overruns,&f->budget_hits);
  if(f->overruns!=old){wire_v3_stream_init(&f->stream);return 0;}
  uint32_t start=f->consumed;
  for(unsigned i=0;i<n;i++)scratch[i]=f->dma[(start+i)%sizeof(f->dma)];
  if(f->during_copy) {
    uint8_t incoming[HOST_RX_TEST_CAPACITY]={0};assert(f->during_copy<=sizeof(incoming));
    produce(f,incoming,f->during_copy);f->during_copy=0;
  }
  if(!runtime_rx_copy_safe(f->produced,start,sizeof(f->dma),f->now,f->now,0)) {
    f->consumed=f->produced;wire_v3_stream_init(&f->stream);f->overruns++;return 0;
  }
  f->consumed+=n;
  for(unsigned i=0;i<n;i++) {
    wire_v3_frame_t frame;
    if(wire_v3_stream_feed_bounded(&f->stream,scratch[i],126U,&frame)) {
      f->decoded++;assert(gnss_relay_wire_consume(&f->wire,&frame,f->now));
    }
  }
  return n;
}
static void drain(fixture_t *f)
{for(unsigned turn=0;f->consumed!=f->produced;turn++){assert(turn<HOST_RX_TEST_CAPACITY/64U+2U);poll_rx(f,f->now_ms+1);}}
static size_t envelope(fixture_t *f,uint8_t *out,uint8_t kind,uint32_t id,const uint8_t *bytes,size_t n)
{
  wire_v3_header_t h={.kind=kind,.attempt_sequence=id};memcpy(h.boot_id,f->session.boot_id,16);
  size_t length=wire_v3_encode(out,256,&h,bytes,n);assert(length);return length;
}
static void open_wire(fixture_t *f,const uint8_t nonce[16],uint32_t epoch)
{
  wire_payload_gnss_relay_open_t p={.target_epoch=epoch};uint8_t bytes[64],wire[256];
  memcpy(p.relay_nonce,nonce,16);memcpy(p.expected_uid,moving,5);
  size_t n=wire_schema_encode_gnss_relay_open(bytes,sizeof(bytes),&p);assert(n);
  n=envelope(f,wire,WIRE_KIND_GNSS_RELAY_OPEN,0,bytes,n);produce(f,wire,n);drain(f);
}
static void ready(fixture_t *f)
{init(f);barrier(f);open_wire(f,host_nonce,f->relay.status.target_epoch);assert(f->relay.open);}
static size_t fragment_wire(fixture_t *f,uint8_t *wire,const uint8_t *rtcm,uint16_t at,uint16_t total,uint32_t id)
{
  wire_payload_gnss_rtcm_fragment_t p={.target_epoch=f->relay.status.target_epoch,
    .offset=at,.total_length=total,.remaining_ttl_ms=1000};
  memcpy(p.relay_nonce,host_nonce,16);p.data.size=(uint16_t)(total-at>64?64:total-at);
  memcpy(p.data.bytes,rtcm+at,p.data.size);uint8_t bytes[WIRE_PAYLOAD_GNSS_RTCM_FRAGMENT_BYTES];
  size_t n=wire_schema_encode_gnss_rtcm_fragment(bytes,sizeof(bytes),&p);assert(n);
  return envelope(f,wire,WIRE_KIND_GNSS_RTCM_FRAGMENT,id,bytes,n);
}
static size_t rtcm_frame(uint8_t *p,unsigned payload)
{
  p[0]=0xd3;p[1]=(uint8_t)(payload>>8);p[2]=(uint8_t)payload;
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
static void feed_fragment(fixture_t *f,const uint8_t *p,uint16_t at,uint16_t n,uint32_t id)
{uint8_t wire[256];size_t count=fragment_wire(f,wire,p,at,n,id);produce(f,wire,count);drain(f);}
static void service(fixture_t *f)
{gnss_relay_wire_service(&f->wire,f->now,f->now_ms);}
static void test_boot_barrier_and_typed_dispatch(void)
{
  fixture_t f;init(&f);uint32_t epoch=f.relay.status.target_epoch;
  open_wire(&f,host_nonce,epoch);assert(!f.relay.open && !f.wire.ack_pending);
  wire_session_tx_completed(&f.session,WIRE_KIND_CLOCK_REF);
  open_wire(&f,host_nonce,epoch);assert(!f.relay.open);
  barrier(&f);f.session.boot_id[15]^=1;
  /* Encode against an old immutable MCU boot, then dispatch under the new one. */
  uint8_t wire[256],bytes[64];wire_payload_gnss_relay_open_t p={.target_epoch=epoch};
  memcpy(p.relay_nonce,host_nonce,16);memcpy(p.expected_uid,moving,5);
  size_t n=wire_schema_encode_gnss_relay_open(bytes,sizeof(bytes),&p);
  n=envelope(&f,wire,WIRE_KIND_GNSS_RELAY_OPEN,0,bytes,n);
  f.session.boot_id[15]^=1;produce(&f,wire,n);drain(&f);assert(!f.relay.open);
  n=envelope(&f,wire,WIRE_KIND_GNSS_RELAY_OPEN,1,bytes,
    wire_schema_encode_gnss_relay_open(bytes,sizeof(bytes),&p));
  produce(&f,wire,n);drain(&f);assert(!f.relay.open); /* Nonzero heartbeat cannot establish a session. */
  n=envelope(&f,wire,WIRE_KIND_GNSS_RELAY_OPEN,0,0,0);
  produce(&f,wire,n);drain(&f);assert(!f.relay.open); /* Typed required fields. */
  open_wire(&f,host_nonce,epoch);assert(f.relay.open);service(&f);
  assert(f.ack.state==0 && f.ack.reason==GNSS_RELAY_OK && f.ack_id==0);
  uint64_t progress=f.relay.session_progress_us;
  open_wire(&f,host_nonce,epoch);service(&f);assert(f.relay.session_progress_us==progress);
}
static void test_max_fragment_dma_and_duplicate_tc(void)
{
  fixture_t f;ready(&f);uint8_t frame[1029],wire[256];size_t n=rtcm_frame(frame,1023);
  feed_fragment(&f,frame,0,(uint16_t)n,7);feed_fragment(&f,frame,64,(uint16_t)n,7);
  size_t length=fragment_wire(&f,wire,frame,128,(uint16_t)n,7);assert(length==127);
  unsigned decoded=f.decoded;uint32_t overruns=f.overruns;
  wire[length++]=0;produce(&f,wire,length); /* Valid empty delimiter after 127B. */
  assert(poll_rx(&f,f.now_ms+1)==64 && f.decoded==decoded);
  assert(poll_rx(&f,f.now_ms+1)==64 && f.decoded==decoded+1);
  assert(f.relay.used==192 && f.overruns==overruns && f.budget_hits);
  for(uint16_t at=192;at<n;at=(uint16_t)(at+64))feed_fragment(&f,frame,at,(uint16_t)n,7);
  assert(f.relay.status.state==GNSS_RELAY_QUEUED);service(&f);
  assert(!f.completed_acks && f.ack.state==GNSS_RELAY_QUEUED);
  unsigned calls=f.uart_calls;gnss_relay_service(&f.relay,f.now,0);service(&f);
  assert(f.uart_calls==calls+1 && f.uart_length==1029 && !memcmp(f.uart_last,frame,n));
  assert(f.uart_owned==f.relay.frame && f.ack.state==GNSS_RELAY_SENDING && !f.completed_acks);
  feed_fragment(&f,frame,1024,(uint16_t)n,7);service(&f);
  gnss_relay_service(&f.relay,f.now,0);assert(f.uart_calls==calls+1 && !f.completed_acks);
  assert(gnss_relay_tx_complete(&f.relay,1,1)==GNSS_RELAY_TX_NONE);
  gnss_relay_service(&f.relay,f.now,0);service(&f);assert(!f.completed_acks);
  for(unsigned i=0;i<90;i++)assert(!poll_rx(&f,f.now_ms+1));
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_RTCM);
  gnss_relay_service(&f.relay,f.now,0);service(&f);
  assert(f.completed_acks==1 && f.ack.state==GNSS_RELAY_COMPLETE && f.ack_id==7);
  feed_fragment(&f,frame,1024,(uint16_t)n,7);service(&f);
  gnss_relay_service(&f.relay,f.now,0);
  assert(f.uart_calls==calls+1 && f.relay.status.tx_completed==1);
  assert(f.ack.reason==GNSS_RELAY_DUPLICATE && f.ack.state==GNSS_RELAY_COMPLETE);
}
static void test_rx_gap_overrun_and_delimiter_recovery(void)
{
  fixture_t f;ready(&f);uint8_t frame[1029],wire[256];size_t n=rtcm_frame(frame,1023);
  feed_fragment(&f,frame,0,(uint16_t)n,1);feed_fragment(&f,frame,64,(uint16_t)n,1);
  size_t length=fragment_wire(&f,wire,frame,128,(uint16_t)n,1);assert(length==127);
  produce(&f,wire,64);assert(poll_rx(&f,f.now_ms+1)==64 && f.stream.used==64);
  uint32_t before=f.overruns;produce(&f,wire+64,length-64);
  assert(!poll_rx(&f,f.now_ms+(uint32_t)(runtime_rx_guard_us(sizeof f.dma)/1000U)));assert(f.overruns==before+1 && !f.stream.used);
  assert(f.relay.used==128 && f.consumed==f.produced);
  uint8_t zero=0;produce(&f,&zero,1);drain(&f); /* Explicit boundary recovery. */
  produce(&f,wire,length);drain(&f);assert(f.relay.used==192);
  /* Full DMA ring, even with 1ms poll cadence, cannot identify overwritten bytes. */
  uint8_t noise[HOST_RX_TEST_CAPACITY];memset(noise,0x55,sizeof(noise));before=f.overruns;
  produce(&f,noise,sizeof(noise));assert(!poll_rx(&f,f.now_ms+1));
  assert(f.overruns==before+1 && f.consumed==f.produced && !f.stream.used);
  produce(&f,&zero,1);drain(&f);
  feed_fragment(&f,frame,192,(uint16_t)n,1);assert(f.relay.used==256);
  /* A 127-nonzero-byte body exceeds the 126-byte input bound. */
  uint8_t oversized[128];memset(oversized,0x55,127);oversized[127]=0;
  produce(&f,oversized,sizeof(oversized));drain(&f);assert(f.stream.oversize==1 && !f.stream.discarding);
  /* New DMA writes during scratch copying are rechecked before dispatch. */
  length=fragment_wire(&f,wire,frame,256,(uint16_t)n,1);produce(&f,wire,64);
  before=f.overruns;f.during_copy=HOST_RX_TEST_CAPACITY-65U; /* one byte below the ring capacity */
  assert(poll_rx(&f,f.now_ms+1)==64 && f.overruns==before && f.stream.used==64);
  drain(&f);assert(f.relay.used==256 && !f.stream.used);
  produce(&f,wire,64);f.during_copy=HOST_RX_TEST_CAPACITY-64U; /* exactly one ring: overwritten */
  assert(!poll_rx(&f,f.now_ms+1) && f.overruns==before+1);
  assert(f.relay.used==256 && f.consumed==f.produced && !f.stream.used);
  produce(&f,&zero,1);drain(&f);
  produce(&f,wire,length);drain(&f);assert(f.relay.used==320 && !f.relay.status.tx_started);
}
static void close_wire(fixture_t *f)
{
  wire_payload_gnss_relay_close_t p;memcpy(p.relay_nonce,host_nonce,16);
  uint8_t bytes[32],wire[256];size_t n=wire_schema_encode_gnss_relay_close(bytes,sizeof(bytes),&p);
  n=envelope(f,wire,WIRE_KIND_GNSS_RELAY_CLOSE,0,bytes,n);produce(f,wire,n);drain(f);
}
static void test_immutable_completion_context(void)
{
  fixture_t f;ready(&f);uint8_t p[32],next_nonce[16];size_t n=rtcm_frame(p,10);
  uint32_t epoch=f.relay.status.target_epoch;feed_fragment(&f,p,0,(uint16_t)n,9);service(&f);
  gnss_relay_service(&f.relay,f.now,0);service(&f);assert(f.ack.state==GNSS_RELAY_SENDING);
  close_wire(&f);uint32_t next=f.relay.status.target_epoch;service(&f);
  assert(next>epoch && !f.relay.open && f.ack.state==6 && f.ack.target_epoch==epoch);
  memcpy(next_nonce,host_nonce,16);next_nonce[15]^=0x44;
  open_wire(&f,next_nonce,next);service(&f);assert(!f.relay.open && f.ack.reason==GNSS_RELAY_BUSY);
  assert(!f.completed_acks);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_RTCM);
  assert(!poll_rx(&f,f.now_ms+1));gnss_relay_service(&f.relay,f.now,0);service(&f);
  assert(f.ack.state==GNSS_RELAY_COMPLETE && f.ack.target_epoch==epoch && f.ack_id==9);
  assert(!memcmp(f.ack.relay_nonce,host_nonce,16) && f.relay.status.target_epoch==next);
  open_wire(&f,next_nonce,next);service(&f);assert(f.relay.open && !memcmp(f.relay.host_nonce,next_nonce,16));
  open_wire(&f,host_nonce,epoch);service(&f);
  assert(f.ack.reason==GNSS_RELAY_EPOCH && !memcmp(f.relay.host_nonce,next_nonce,16));
}
static void test_old_boot_completion_suppressed(void)
{
  fixture_t f;ready(&f);uint8_t p[32];size_t n=rtcm_frame(p,10);
  feed_fragment(&f,p,0,(uint16_t)n,11);service(&f);
  gnss_relay_service(&f.relay,f.now,0);service(&f);
  assert(f.relay.status.state==GNSS_RELAY_SENDING && !f.completed_acks);
  unsigned acks=f.acks;
  assert(wire_session_rotate_counter(&f.session,2));gnss_relay_wire_reset(&f.wire);
  assert(f.session.barrier_pending && !f.relay.open && f.uart_owned==f.relay.frame);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_RTCM);
  assert(!poll_rx(&f,f.now_ms+1));gnss_relay_service(&f.relay,f.now,0);service(&f);
  assert(f.relay.status.tx_completed==1 && !f.completed_acks && f.acks==acks);
}
static void test_ack_normal_queue_and_retry(void)
{
  fixture_t f;ready(&f);f.hold_queue=1;uint8_t p[8]={0};
  assert(runtime_tx_push_tagged(&f.queue,p,sizeof(p),f.now_ms,0,WIRE_KIND_HELLO));
  runtime_tx_mark_started(&f.queue);
  for(unsigned i=0;i<2;i++)assert(runtime_tx_push_tagged(&f.queue,p,sizeof(p),f.now_ms,0,WIRE_KIND_WHEEL));
  unsigned acks=f.acks;service(&f);
  assert(f.wire.ack_pending && f.acks==acks && f.queue.full_drops==1);
  assert(f.queue.slots[f.queue.tail].kind==WIRE_KIND_HELLO && f.queue.count==3);
  runtime_tx_complete(&f.queue,1);set_time(&f,f.now_ms+5);service(&f);
  assert(!f.wire.ack_pending && f.acks==acks+1 && f.queue.count==3);
  assert(f.queue.slots[f.queue.tail].kind==WIRE_KIND_WHEEL);
  assert(f.queue.slots[(f.queue.tail+2U)%RUNTIME_TX_SLOTS].kind==WIRE_KIND_GNSS_RELAY_ACK);
}
static void make_pvt(uint8_t p[92])
{
  memset(p,0,92);wire_v3_write_u32(p,100000);wire_v3_write_u16(p+4,2026);
  p[6]=10;p[7]=23;p[8]=14;p[9]=25;p[10]=30;p[11]=7;p[20]=3;p[21]=0x83;p[23]=22;
  wire_v3_write_u32(p+24,(uint32_t)-1234567890);wire_v3_write_u32(p+28,312345678);
  wire_v3_write_u32(p+32,123456);wire_v3_write_u32(p+36,100111);
  wire_v3_write_u32(p+40,12);wire_v3_write_u32(p+44,20);
}
static void test_periodic_status_and_false_empty_gga(void)
{
  fixture_t f;ready(&f);set_time(&f,f.wire.next_gga_ms);service(&f);
  assert(f.ggas==1 && !f.gga.pvt_valid && !f.gga.gga.size && f.statuses);
  assert(!memcmp(f.gga.relay_nonce,host_nonce,16) && !memcmp(f.gga.target_uid,moving,5));
  uint8_t p[92];make_pvt(p);gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  set_time(&f,f.wire.next_gga_ms);service(&f);
  assert(f.ggas==2 && f.gga.pvt_valid && f.gga.gga.size>0 && f.wire.last_gga_valid);
  assert(f.gga.pvt_itow_ms==100000 && f.gga.pvt_receive_age_ms==1000);
  unsigned ggas=f.ggas;p[21]=0;set_time(&f,f.now_ms+1);
  gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);service(&f);
  assert(f.ggas==ggas+1 && !f.gga.pvt_valid && !f.gga.gga.size && !f.wire.last_gga_valid);
  assert(!f.gga.pvt_itow_ms && !f.gga.pvt_received_tick_us && !f.gga.pvt_receive_age_ms);
}
static void test_microsecond_gap_guard(void)
{
  uint32_t consumed=0,overruns=0,hits=0;uint64_t previous=1999;uint8_t seen=1;
  /* HAL ticks would change1->3 even though only1500us elapsed. */
  assert(runtime_rx_batch(127,&consumed,3499,3499,&previous,&seen,256,64,&overruns,&hits)==64);
  assert(!overruns && hits==1);consumed+=64;
  assert(runtime_rx_batch(127,&consumed,4999,4999,&previous,&seen,256,64,&overruns,&hits)==63);
  assert(!overruns);consumed=127;
  /* Exactly2000us remains an ambiguity, including empty modulo DMA. */
  assert(!runtime_rx_batch(127,&consumed,6999,6999,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==1 && consumed==127);
  assert(runtime_rx_batch(155,&consumed,8998,8998,&previous,&seen,256,64,&overruns,&hits)==28);
  assert(overruns==1);consumed=155;
  /* One-microsecond boundary, DMA capacity and timer discontinuity retain
   * fail-closed behavior rather than resurrecting a partial frame. */
  assert(!runtime_rx_batch(200,&consumed,10998,10998,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==2 && consumed==200);
  assert(!runtime_rx_batch(456,&consumed,11998,11998,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==3 && consumed==456);
  previous=UINT32_MAX-1000U;
  assert(runtime_rx_batch(484,&consumed,(uint64_t)UINT32_MAX+499U,(uint64_t)UINT32_MAX+499U,&previous,&seen,256,64,&overruns,&hits)==28);
  assert(overruns==3);consumed=484;
  assert(!runtime_rx_batch(500,&consumed,100,100,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==4 && consumed==500);
  previous=999;seen=1;consumed=0;overruns=hits=0;
  /* Actual1002us gap can cross two HAL millisecond ticks. DMA snapshot
   * duration is enclosed rather than being subtracted from this gap. */
  assert(runtime_rx_batch(28,&consumed,2001,2003,&previous,&seen,256,64,&overruns,&hits)==28);
  assert(!overruns && previous==2001);consumed=28;
  assert(!runtime_rx_batch(28,&consumed,3999,4001,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==1 && previous==3999); /*1998us before,2000us inclusive bound*/
  assert(!runtime_rx_batch(56,&consumed,5000,4999,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==2); /*Clock ran backwards during the snapshot.*/
  previous=UINT64_MAX-1000U;
  assert(!runtime_rx_batch(84,&consumed,499,501,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==3); /*A uint64 wrap must not disguise a backwards clock.*/
  consumed=0;seen=0;overruns=hits=0;
  assert(runtime_rx_batch(255,&consumed,1000,1001,&previous,&seen,256,64,&overruns,&hits)==64);
  assert(!overruns && hits==1); /*A capacity-1 backlog keeps the64-byte budget.*/
  consumed=0;seen=0;overruns=hits=0;
  assert(!runtime_rx_batch(28,&consumed,0,6000,&previous,&seen,256,64,&overruns,&hits));
  assert(overruns==1 && consumed==28); /*First snapshot can itself hide DMA wraps.*/
}
static void test_heartbeat_and_idempotent_close(void)
{
  fixture_t f;ready(&f);
  uint32_t epoch=f.relay.status.target_epoch;
  wire_payload_gnss_relay_open_t p={.target_epoch=epoch};
  memcpy(p.relay_nonce,host_nonce,16);memcpy(p.expected_uid,moving,5);
  uint8_t bytes[64],encoded[256];
  size_t n=wire_schema_encode_gnss_relay_open(bytes,sizeof(bytes),&p);assert(n);
  set_time(&f,f.now_ms+1000);poll_rx(&f,f.now_ms);
  size_t size=envelope(&f,encoded,WIRE_KIND_GNSS_RELAY_OPEN,1,bytes,n);
  produce(&f,encoded,size);drain(&f);gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  assert(f.relay.last_heartbeat_id==1 && f.ack_id==1 && f.ack.state==0 && !f.ack.reason);
  uint64_t progress=f.relay.session_progress_us;
  set_time(&f,f.now_ms+500);poll_rx(&f,f.now_ms);produce(&f,encoded,size);drain(&f);
  gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  assert(f.relay.session_progress_us==progress && f.ack_id==1);
  wire_payload_gnss_relay_close_t c;memcpy(c.relay_nonce,host_nonce,16);
  n=wire_schema_encode_gnss_relay_close(bytes,sizeof(bytes),&c);assert(n);
  size=envelope(&f,encoded,WIRE_KIND_GNSS_RELAY_CLOSE,0,bytes,n);
  produce(&f,encoded,size);drain(&f);gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  assert(!f.relay.open && f.ack.state==6 && f.ack.target_epoch==epoch);
  uint32_t retired=f.relay.status.target_epoch;
  produce(&f,encoded,size);drain(&f);gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  assert(f.ack.state==6 && f.ack.target_epoch==epoch && f.relay.status.target_epoch==retired);
  uint8_t next_nonce[16];memcpy(next_nonce,host_nonce,16);next_nonce[0]^=0x55;
  open_wire(&f,next_nonce,retired);gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  unsigned acknowledgements=f.acks;
  produce(&f,encoded,size);drain(&f);gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  assert(f.relay.open && f.relay.status.target_epoch==retired && f.acks==acknowledgements+1);
  assert(f.ack.state==6 && f.ack.target_epoch==epoch && !memcmp(f.ack.relay_nonce,host_nonce,16));
  /* An automatically expired lease also ACKs CLOSE in its original epoch. */
  ready(&f);epoch=f.relay.status.target_epoch;
  set_time(&f,f.now_ms+3000);poll_rx(&f,f.now_ms);gnss_relay_service(&f.relay,f.now,1);
  assert(!f.relay.open);
  produce(&f,encoded,size);drain(&f);gnss_relay_wire_service(&f.wire,f.now,f.now_ms);
  assert(f.ack.state==6 && f.ack.target_epoch==epoch);
}
static void test_periodic_admission_retry_and_coalescing(void)
{
  fixture_t f;ready(&f);service(&f);
  f.wire.next_status_ms=f.wire.next_gga_ms=f.now_ms;
  uint32_t due=f.now_ms;f.reject_reports=1;
  unsigned attempts=f.report_attempts;
  service(&f);assert(f.report_attempts==attempts+2);
  assert(f.wire.status_source==0 && f.wire.next_status_ms==due && f.wire.next_gga_ms==due);
  service(&f);set_time(&f,due+4);service(&f);
  assert(f.report_attempts==attempts+2);
  set_time(&f,due+5);f.reject_reports=0;service(&f);
  assert(f.report_attempts==attempts+4 && f.statuses==1 && f.ggas==1);
  assert(f.status.source_id==10 && f.wire.status_source==1);
  assert(f.wire.next_status_ms==due+500 && f.wire.next_gga_ms==due+1000);
  f.reject_reports=1;set_time(&f,due+1600);service(&f);
  assert(f.wire.status_skipped==2 && !f.wire.gga_skipped);
  assert(f.wire.next_status_ms==due+1500 && f.wire.next_gga_ms==due+1000);
  assert(f.wire.status_deferred==2 && f.wire.gga_deferred==2);
  f.reject_reports=0;set_time(&f,due+1605);service(&f);
  assert(f.statuses==2 && f.status.source_id==11 && f.wire.next_status_ms==due+2000);
  /* Known-invalid GGA revocation also survives failed admission; current
   * invalidity is rebuilt on retry, with no stale valid latest snapshot. */
  uint8_t p[92];make_pvt(p);gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  f.wire.next_gga_ms=f.now_ms;f.wire.gga_attempted=0;service(&f);
  assert(f.wire.last_gga_valid);
  p[21]=0;gnss_relay_observe(&f.relay,0,1,7,p,92,f.now,1,1);
  f.reject_reports=1;unsigned ggas=f.ggas;service(&f);
  assert(f.wire.last_gga_valid && f.wire.gga_revocation_pending && f.ggas==ggas);
  attempts=f.report_attempts;service(&f);assert(f.report_attempts==attempts);
  f.reject_reports=0;set_time(&f,f.now_ms+5);service(&f);
  assert(f.ggas==ggas+1 && !f.wire.last_gga_valid && !f.gga.pvt_valid && !f.gga.gga.size);
}
static void test_gpio_status_without_uid(void)
{
  fixture_t f;ready(&f);
  memset(f.relay.receiver[0].uid,0,5);memset(f.relay.receiver[1].uid,0,5);
  f.wire.next_status_ms=f.now_ms;service(&f);
  assert(f.status.source_id==10 && f.status.role==1);
  assert(!(f.status.proof_flags&1U) && (f.status.proof_flags&126U)==126U);
  assert(f.relay.status.target_ready && f.relay.status.target_source==0);
  set_time(&f,f.now_ms+500);service(&f);
  assert(f.status.source_id==11 && f.status.role==2 && (f.status.proof_flags&2U));
  assert(!(f.status.proof_flags&65U)); /* no UID presence and never B target */
}
static uint16_t audit_payload(uint8_t group,uint8_t *p)
{
  memset(p,0,48);p[0]=1;unsigned at=4;
  for(unsigned i=0;i<gnss_audit_key_counts[group];i++) {
    uint32_t key=gnss_audit_keys[group][i];wire_v3_write_u32(p+at,key);at+=4;
    if((key>>28)==4U){wire_v3_write_u32(p+at,115200);at+=4;}
    else p[at++]=1;
  }
  return (uint16_t)at;
}
static void test_readonly_audit_fairness_and_failures(void)
{
  fixture_t f;ready(&f);
  /* B group0 is reused from its identical ready readback without a second
   * ambiguous VALGET. Exercise B group1's independent timeout below. */
  f.relay.receiver[1].audit_group=1;
  uint64_t proof=f.relay.receiver[0].verified_us;
  uint32_t epoch=f.relay.status.target_epoch;
  set_time(&f,f.now_ms+501);poll_rx(&f,f.now_ms);
  unsigned calls=f.uart_calls;
  gnss_relay_service(&f.relay,f.now,1);assert(f.uart_calls==calls);
  gnss_relay_service(&f.relay,f.now,0);
  assert(f.relay.tx_audit && f.relay.receiver[0].audit_awaiting);
  assert(f.relay.tx_owner==GNSS_RELAY_TX_DISCOVERY && f.uart_owned==f.relay.control);
  uint8_t owned[40];memcpy(owned,f.uart_owned,f.uart_length);size_t owned_length=f.uart_length;
  uint8_t frame[64];size_t n=rtcm_frame(frame,20);
  feed_fragment(&f,frame,0,(uint16_t)n,17);
  gnss_relay_service(&f.relay,f.now,0);
  assert(f.uart_calls==calls+1 && !memcmp(owned,f.uart_owned,owned_length));
  assert(f.relay.status.state==GNSS_RELAY_QUEUED);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_DISCOVERY);
  gnss_relay_service(&f.relay,f.now,0);
  assert(f.uart_calls==calls+2 && f.relay.tx_owner==GNSS_RELAY_TX_RTCM);
  assert(f.relay.receiver[0].audit_awaiting && f.uart_length==n);
  uint8_t response[48];uint16_t length=audit_payload(0,response);
  gnss_relay_observe(&f.relay,0,6,0x8b,response,length,f.now,1,1);
  assert(f.relay.receiver[0].audit_valid==1);
  assert(f.relay.receiver[0].audit_status[0]==GNSS_AUDIT_READBACK);
  assert(f.relay.receiver[0].verified_us==proof);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_RTCM);
  gnss_relay_service(&f.relay,f.now,0);service(&f);
  assert(f.completed_acks==1 && f.ack_id==17);
  assert(f.relay.status.target_ready && f.relay.status.target_epoch==epoch);
  /* B audit begins after RTCM TC, never delays that correction. Its missing
   * reply leaves original proof/session timestamp untouched. */
  assert(f.relay.tx_audit && f.relay.receiver[1].audit_awaiting);
  uint64_t progress=f.relay.session_progress_us;
  assert(gnss_relay_tx_complete(&f.relay,1,1)==GNSS_RELAY_TX_DISCOVERY);
  gnss_relay_service(&f.relay,f.now,0);
  set_time(&f,f.now_ms+501);gnss_relay_service(&f.relay,f.now,0);
  assert(f.relay.receiver[1].audit_timeouts==1);
  assert(f.relay.receiver[1].audit_status[1]==GNSS_AUDIT_TIMEOUT);
  assert(!f.relay.receiver[1].audit_valid);
  assert(f.relay.receiver[0].verified_us==proof && f.relay.session_progress_us==progress);
  assert(f.relay.status.target_ready && f.relay.status.target_epoch==epoch);
  /* A's next group rejects malformed readback without revoking readiness. */
  assert(f.relay.tx_audit && f.relay.receiver[0].audit_awaiting);
  assert(gnss_relay_tx_complete(&f.relay,0,1)==GNSS_RELAY_TX_DISCOVERY);
  response[0]=9;
  gnss_relay_observe(&f.relay,0,6,0x8b,response,length,f.now,1,1);
  gnss_relay_service(&f.relay,f.now,0);
  assert(f.relay.receiver[0].audit_status[1]==GNSS_AUDIT_MALFORMED);
  assert(f.relay.receiver[0].audit_rejected==1 && f.relay.receiver[0].audit_valid==1);
  assert(f.relay.receiver[0].verified_us==proof && f.relay.status.target_ready);
  /* Source reset atomically clears diagnostic values/validity; a late reply
   * from the previous epoch cannot restore them or refresh proof. */
  gnss_relay_observe(&f.relay,0,0xff,0xff,0,0,f.now,1,2);
  assert(!f.relay.receiver[0].audit_valid && !f.relay.receiver[0].proof_valid);
  length=audit_payload(0,response);
  gnss_relay_observe(&f.relay,0,6,0x8b,response,length,f.now,1,2);
  assert(!f.relay.receiver[0].audit_valid && !f.relay.receiver[0].proof_valid);
  /* An audit's missing physical TC cannot release/reuse the CONTROL buffer.
   * Its eventual failed TC cannot relabel the already advanced next group. */
  fixture_t g;ready(&g);set_time(&g,g.now_ms+501);
  gnss_relay_service(&g.relay,g.now,0);
  assert(g.relay.tx_audit && g.relay.receiver[0].audit_awaiting);
  memcpy(owned,g.uart_owned,g.uart_length);owned_length=g.uart_length;
  proof=g.relay.receiver[0].verified_us;progress=g.relay.session_progress_us;
  set_time(&g,g.now_ms+501);gnss_relay_service(&g.relay,g.now,0);
  assert(g.relay.stalled && g.relay.tx_owner==GNSS_RELAY_TX_DISCOVERY);
  assert(!memcmp(owned,g.uart_owned,owned_length));
  assert(g.relay.receiver[0].audit_status[0]==GNSS_AUDIT_TIMEOUT);
  assert(g.relay.receiver[0].audit_group==1 && g.relay.receiver[0].audit_status[1]==GNSS_AUDIT_UNKNOWN);
  assert(g.relay.receiver[0].verified_us==proof && g.relay.session_progress_us==progress);
  assert(g.relay.status.target_ready && g.relay.open);
  assert(gnss_relay_tx_complete(&g.relay,0,0)==GNSS_RELAY_TX_DISCOVERY);
  gnss_relay_service(&g.relay,g.now,0);
  assert(g.relay.receiver[0].audit_status[1]==GNSS_AUDIT_UNKNOWN);
  assert(g.relay.status.target_ready && g.relay.open);
}
int main(void)
{
  assert(!runtime_rx_copy_valid(0,0,0));
  assert(runtime_rx_copy_valid(254,UINT32_MAX,256));
  assert(!runtime_rx_copy_valid(255,UINT32_MAX,256));
  test_boot_barrier_and_typed_dispatch();test_max_fragment_dma_and_duplicate_tc();
  test_rx_gap_overrun_and_delimiter_recovery();test_immutable_completion_context();
  test_old_boot_completion_suppressed();test_ack_normal_queue_and_retry();
  test_periodic_status_and_false_empty_gga();test_microsecond_gap_guard();
  test_heartbeat_and_idempotent_close();
  test_readonly_audit_fairness_and_failures();
  test_periodic_admission_retry_and_coalescing();
  test_gpio_status_without_uid();
  puts("host relay wire: 11 production groups passed (127B typed PB, 64/64 DMA, us-accurate2ms/gap/overrun recovery, once TX/TC, immutable ACK, normal queue, false-empty GGA)");
  return 0;
}
