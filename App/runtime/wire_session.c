#include "wire_session.h"
#include <string.h>
void wire_session_init(wire_session_t *s,const uint8_t boot_id[16],uint8_t valid)
{
  memset(s,0,sizeof(*s));
  if(boot_id){memcpy(s->boot_id,boot_id,16);memcpy(s->base_boot_id,boot_id,16);}
  s->counter_epoch=1;
  s->barrier_pending=1;
  s->boot_valid=valid!=0;
}
int wire_session_rotate_counter(wire_session_t *s,uint32_t epoch)
{
  if(!s || !epoch || epoch<=s->counter_epoch){if(s)s->boot_valid=0;return 0;}
  memcpy(s->boot_id,s->base_boot_id,16);
  uint32_t tail=wire_v3_read_u32(s->base_boot_id+12)^(epoch-1U);
  wire_v3_write_u32(s->boot_id+12,tail);s->counter_epoch=epoch;
  memset(s->sequence,0,sizeof(s->sequence));s->probe_seen=0;
  s->barrier_pending=1;s->hello_completed=0;
  s->candidate.valid=s->delivered.valid=0;
  return s->boot_valid;
}
void wire_session_tx_completed(wire_session_t *s,uint8_t kind)
{
  if(!s)return;
  if(kind==WIRE_KIND_HELLO)s->hello_completed=1;
  if(kind==WIRE_KIND_CLOCK_REF && s->hello_completed)s->barrier_pending=0;
}
wire_v3_header_t wire_session_header(wire_session_t *s,uint8_t kind,uint64_t clock_us)
{
  wire_v3_header_t h={.kind=kind,.attempt_sequence=s->sequence[kind]++,.clock_us=clock_us};
  memcpy(h.boot_id,s->boot_id,16);return h;
}
wire_v3_header_t wire_session_reply_header(wire_session_t *s,uint32_t request_id)
{
  wire_v3_header_t h=wire_session_header(s,WIRE_KIND_PROBE_REPLY,0);
  h.attempt_sequence=request_id;return h;
}
int wire_session_probe(wire_session_t *s,const wire_v3_frame_t *f,uint32_t now,uint64_t m2,wire_payload_probe_reply_t *out)
{
  uint8_t nonzero=0;
  if(!s || !f || !out || !s->boot_valid || s->barrier_pending || f->header.kind!=WIRE_KIND_PROBE_REQ || f->payload_length)return 0;
  for(unsigned i=0;i<16;++i)nonzero|=f->header.boot_id[i];
  if(!nonzero)return 0;
  nonzero=0;for(unsigned i=0;i<16;++i)nonzero|=s->boot_id[i];
  if(!nonzero)return 0;
  if(s->probe_seen && (uint32_t)(now-s->last_probe_ms)<450U)return 0;
  if(s->probe_seen && !memcmp(s->last_host_nonce,f->header.boot_id,16) &&
      (int32_t)(f->header.attempt_sequence-s->last_request_id)<=0)return 0;
  s->probe_seen=1;s->last_probe_ms=now;s->last_request_id=f->header.attempt_sequence;
  memcpy(s->last_host_nonce,f->header.boot_id,16);
  memcpy(out->echo_nonce,f->header.boot_id,16);
  out->m2_tick_us=m2;out->m3_delta_us=0;
  return 1;
}

static uint8_t nonce_nonzero(const uint8_t n[16])
{uint8_t result=0;for(unsigned i=0;i<16;++i)result|=n[i];return result!=0;}
void wire_session_probe_bind(wire_session_t *s,uint32_t source,uint32_t config,uint64_t m2)
{
  if(!s)return;
  if(s->delivered.valid && memcmp(s->delivered.host_nonce,s->last_host_nonce,16))s->delivered.valid=0;
  s->candidate=(wire_probe_ledger_t){.valid=1,.request_id=s->last_request_id,
    .counter_epoch=s->counter_epoch,.source_epoch=source,.config_epoch=config,.m2_us=m2};
  memcpy(s->candidate.host_nonce,s->last_host_nonce,16);
}
void wire_session_probe_delivered(wire_session_t *s,uint32_t request,uint64_t m2)
{
  if(s && s->candidate.valid && s->candidate.request_id==request && s->candidate.m2_us==m2 &&
      s->candidate.counter_epoch==s->counter_epoch) {
    s->delivered=s->candidate;s->candidate.valid=0;
  }
}
int wire_session_seed_take(wire_session_t *s,const wire_v3_frame_t *frame,
  const wire_payload_coarse_utc_seed_t *seed,uint64_t now,uint32_t source,uint32_t config,
  wire_probe_ledger_t *out)
{
  if(!s || !frame || !seed || !out || !s->boot_valid || s->barrier_pending ||
      !nonce_nonzero(s->boot_id) || !nonce_nonzero(seed->echo_host_nonce) ||
      frame->header.kind!=WIRE_KIND_COARSE_UTC_SEED ||
      memcmp(frame->header.boot_id,s->boot_id,16) || !s->delivered.valid)return 0;
  wire_probe_ledger_t *p=&s->delivered;
  if(now<p->m2_us || now-p->m2_us>UINT64_C(1500000) || p->counter_epoch!=s->counter_epoch ||
      p->source_epoch!=source || p->config_epoch!=config) {p->valid=0;return 0;}
  if(frame->header.attempt_sequence!=p->request_id || memcmp(seed->echo_host_nonce,p->host_nonce,16))return 0;
  *out=*p;p->valid=0; /* Consume even when downstream phase/seed checks reject. */
  return 1;
}
