#include "app_boot_enter.h"
#include <string.h>
static uint8_t nonzero(const uint8_t p[16])
{uint8_t v=0;for(unsigned i=0;i<16;i++)v|=p[i];return v!=0;}
uint8_t app_boot_enter_boot_ready(const uint8_t boot[16],uint8_t valid)
{return boot && valid && nonzero(boot);}
void app_boot_enter_init(app_boot_enter_t *s)
{if(s)memset(s,0,sizeof(*s));}
int app_boot_enter_consume(app_boot_enter_t *s,const wire_v3_frame_t *f,
  const uint8_t boot[16],uint8_t valid,uint32_t now)
{
  if(!s || !f || f->header.kind!=WIRE_KIND_BOOT_ENTER_REQ)return 0;
  wire_payload_boot_enter_req_t p;
  if(!app_boot_enter_boot_ready(boot,valid) || memcmp(boot,f->header.boot_id,16) ||
      !f->header.attempt_sequence || !wire_schema_decode_boot_enter_req(f->payload,f->payload_length,&p) ||
      !nonzero(p.request_nonce)) {s->rejected++;return 1;}
  if(s->pending) {
    if(s->request_id!=f->header.attempt_sequence || memcmp(s->nonce,p.request_nonce,16))s->rejected++;
    return 1; /* Duplicate never renews the deadline or enqueues another ACK. */
  }
  for(unsigned i=0;i<s->history_used;i++)if(!memcmp(s->history[i],p.request_nonce,16)) {
    s->rejected++;return 1;
  }
  /* Fixed recent-request ring: communications failures must never consume a
   * lifetime maintenance quota. Pending duplicates retain their first expiry. */
  memcpy(s->history[s->history_next],p.request_nonce,16);
  s->history_next=(uint8_t)((s->history_next+1U)%APP_BOOT_ENTER_HISTORY);
  if(s->history_used<APP_BOOT_ENTER_HISTORY)s->history_used++;
  memcpy(s->nonce,p.request_nonce,16);memcpy(s->boot,boot,16);
  s->request_id=f->header.attempt_sequence;s->began_ms=now;
  s->pending=1;s->queued=s->reset_ready=0;s->accepted++;return 1;
}
void app_boot_enter_service(app_boot_enter_t *s,uint32_t now,app_boot_enter_send_fn send,void *user)
{
  if(!s || !s->pending)return;
  if((uint32_t)(now-s->began_ms)>=APP_BOOT_ENTER_TIMEOUT_MS) {
    s->pending=s->queued=s->reset_ready=0;s->timeouts++;return;
  }
  if(s->queued || !send)return;
  wire_payload_boot_enter_ack_t p={.status=0};memcpy(p.request_nonce,s->nonce,16);
  uint8_t bytes[WIRE_PAYLOAD_BOOT_ENTER_ACK_BYTES];
  size_t n=wire_schema_encode_boot_enter_ack(bytes,sizeof(bytes),&p);
  wire_v3_header_t h={.kind=WIRE_KIND_BOOT_ENTER_ACK,.attempt_sequence=s->request_id};
  memcpy(h.boot_id,s->boot,16);
  if(n && send(&h,bytes,n,user))s->queued=1;
}
void app_boot_enter_completed(app_boot_enter_t *s,const wire_v3_frame_t *f,uint8_t ok,uint32_t now)
{
  if(!s || !s->pending || !s->queued || !f || f->header.kind!=WIRE_KIND_BOOT_ENTER_ACK ||
      f->header.attempt_sequence!=s->request_id || memcmp(f->header.boot_id,s->boot,16))return;
  wire_payload_boot_enter_ack_t p;
  if(!wire_schema_decode_boot_enter_ack(f->payload,f->payload_length,&p) || memcmp(p.request_nonce,s->nonce,16))return;
  if((uint32_t)(now-s->began_ms)>=APP_BOOT_ENTER_TIMEOUT_MS || !ok) {
    s->pending=s->queued=s->reset_ready=0;s->timeouts++;return;
  }
  s->reset_ready=1;
}
uint8_t app_boot_enter_take_reset(app_boot_enter_t *s)
{
  if(!s || !s->pending || !s->reset_ready)return 0;
  s->pending=s->queued=s->reset_ready=0;return 1;
}
