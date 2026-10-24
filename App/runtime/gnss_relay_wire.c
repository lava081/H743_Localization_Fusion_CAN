/* Source contract: protocol/h743/v3/h743.proto; generated wire_schema_generated.h. */
#include "gnss_relay_wire.h"
#include "runtime_budget.h"
#include <limits.h>
#include <string.h>
static uint8_t nonzero(const uint8_t *p,size_t n)
{uint8_t v=0;for(size_t i=0;i<n;++i)v|=p[i];return v!=0;}
void gnss_relay_wire_reset(gnss_relay_wire_t *w)
{if(w){w->ack_pending=0;w->ack_attempted=0;memset(w->frame_boot,0,16);gnss_relay_close(w->relay);}}
void gnss_relay_wire_init(gnss_relay_wire_t *w,gnss_correction_relay_t *r,wire_session_t *s,
  gnss_relay_wire_send_fn send,void *user,uint32_t now)
{
  memset(w,0,sizeof(*w));w->relay=r;w->session=s;w->send=send;w->user=user;
  w->next_status_ms=now+250U;w->next_gga_ms=now+750U;
}
static void ack(gnss_relay_wire_t *w,const uint8_t nonce[16],uint32_t epoch,
  uint32_t id,uint8_t state,uint8_t reason,uint16_t offset,uint8_t credit)
{
  wire_payload_gnss_relay_ack_t *a=&w->pending_ack;
  memcpy(a->relay_nonce,nonce,16);a->target_epoch=epoch;a->state=state;
  a->reason=reason;a->next_offset=offset;a->credit_bytes=credit;
  w->pending_id=id;w->ack_pending=1;w->ack_attempted=0;
}
int gnss_relay_wire_consume(gnss_relay_wire_t *w,const wire_v3_frame_t *f,uint64_t now)
{
  uint8_t kind=f->header.kind;
  if(kind!=WIRE_KIND_GNSS_RELAY_OPEN && kind!=WIRE_KIND_GNSS_RTCM_FRAGMENT &&
      kind!=WIRE_KIND_GNSS_RELAY_CLOSE)return 0;
  wire_session_t *s=w->session;gnss_correction_relay_t *r=w->relay;
  if(!s->boot_valid || s->barrier_pending || !nonzero(s->boot_id,16) ||
      memcmp(f->header.boot_id,s->boot_id,16))return 1;
  if(kind==WIRE_KIND_GNSS_RELAY_OPEN) {
    wire_payload_gnss_relay_open_t p;
    if(!wire_schema_decode_gnss_relay_open(f->payload,f->payload_length,&p))return 1;
    uint32_t id=f->header.attempt_sequence;
    int reason=id?gnss_relay_keepalive(r,p.relay_nonce,p.expected_uid,p.target_epoch,id,now):
      gnss_relay_open(r,p.relay_nonce,p.expected_uid,p.target_epoch,now);
    gnss_relay_status_t status=gnss_relay_status(r,now);
    ack(w,p.relay_nonce,p.target_epoch,id,reason==GNSS_RELAY_OK?0:5,(uint8_t)reason,
      0,reason==GNSS_RELAY_OK?status.credit_bytes:0);
  } else if(kind==WIRE_KIND_GNSS_RTCM_FRAGMENT) {
    wire_payload_gnss_rtcm_fragment_t p;
    if(!f->header.attempt_sequence || !wire_schema_decode_gnss_rtcm_fragment(f->payload,f->payload_length,&p))return 1;
    int reason=gnss_relay_fragment(r,p.relay_nonce,p.target_epoch,f->header.attempt_sequence,
      p.offset,p.total_length,p.data.bytes,(uint8_t)p.data.size,p.remaining_ttl_ms,now);
    gnss_relay_status_t status=gnss_relay_status(r,now);
    if(reason==GNSS_RELAY_OK)memcpy(w->frame_boot,s->boot_id,16);
    uint8_t accepted=reason==GNSS_RELAY_OK || reason==GNSS_RELAY_DUPLICATE;
    ack(w,p.relay_nonce,p.target_epoch,f->header.attempt_sequence,accepted?status.state:5,
      (uint8_t)reason,accepted?(uint16_t)status.next_offset:0,accepted?status.credit_bytes:0);
  } else {
    wire_payload_gnss_relay_close_t p;
    if(f->header.attempt_sequence || !wire_schema_decode_gnss_relay_close(f->payload,f->payload_length,&p))return 1;
    if(!nonzero(r->host_nonce,16))return 1;
    if(memcmp(p.relay_nonce,r->host_nonce,16)) {
      if(nonzero(r->retired_nonce,16) && !memcmp(p.relay_nonce,r->retired_nonce,16))
        ack(w,p.relay_nonce,r->retired_target_epoch,0,6,GNSS_RELAY_OK,0,0);
      return 1;
    }
    /* The last retired nonce may retry CLOSE after a lost ACK or idle expiry.
     * Reply in its ORIGINAL route epoch; never bump again or affect a new nonce. */
    uint32_t epoch=r->session_target_epoch;gnss_relay_close(r);
    ack(w,p.relay_nonce,epoch,0,6,GNSS_RELAY_OK,0,0);
  }
  return 1;
}
static __attribute__((noinline)) int report_status(gnss_relay_wire_t *w,uint64_t now)
{
  gnss_correction_relay_t *r=w->relay;unsigned source=w->status_source;
  gnss_relay_status_t status=gnss_relay_status(r,now);
  const gnss_relay_receiver_t *v=&r->receiver[source];
  uint8_t fresh=v->proof_valid && now>=v->verified_us && now-v->verified_us<=GNSS_RELAY_PROOF_TTL_US;
  uint64_t age=now>=v->verified_us?(now-v->verified_us)/1000U:UINT32_MAX;
  wire_payload_gnss_relay_status_t p={.source_id=(uint16_t)(10U+source),.source_epoch=v->source_epoch,
    .target_epoch=status.target_epoch,.receiver_uart=v->receiver_uart,.uart_baud=v->baud,
    .moving_rate=v->moving_rate,.configuration_sequence=v->proof_sequence,
    .proof_age_ms=age>UINT32_MAX?UINT32_MAX:(uint32_t)age,.reason=status.reason,
    .tx_completed_frames=status.tx_completed,.tx_failed_frames=status.tx_failed};
  memcpy(p.receiver_uid,v->uid,5);
  if(fresh && nonzero(v->uid,5))p.proof_flags=1U|2U;
  if(fresh && v->rtcm_input)p.proof_flags|=4U;
  if(fresh && v->ubx_input)p.proof_flags|=8U;
  if(fresh && v->ubx_output)p.proof_flags|=16U;
  if(fresh && v->moving_output)p.proof_flags|=32U;
  if(status.target_ready && status.target_source==source)p.proof_flags|=64U;
  if(fresh && v->pvt_valid && now>=v->pvt_received_us && now-v->pvt_received_us<=1500000U)p.proof_flags|=128U;
  if(fresh && !memcmp(v->uid,r->expected_moving_uid,5))p.role=1;
  else if(fresh && !memcmp(v->uid,r->expected_rover_uid,5))p.role=2;
  uint8_t bytes[WIRE_PAYLOAD_GNSS_RELAY_STATUS_BYTES];
  size_t n=wire_schema_encode_gnss_relay_status(bytes,sizeof(bytes),&p);
  if(n && w->send && w->send(WIRE_KIND_GNSS_RELAY_STATUS,bytes,n,0,0,w->user)) {
    w->status_source^=1U;return 1;
  }
  return 0;
}
static __attribute__((noinline)) int report_gga(gnss_relay_wire_t *w,uint64_t now)
{
  gnss_correction_relay_t *r=w->relay;if(!r->open){w->last_gga_valid=0;return 1;}
  gnss_relay_status_t s=gnss_relay_status(r,now);
  wire_payload_gnss_gga_t p={.target_epoch=s.target_epoch,.target_source_id=(uint16_t)(10U+s.target_source),
    .source_epoch=s.source_epoch,.configuration_sequence=s.configuration_sequence};
  if(s.target_source>1U)return 1;
  memcpy(p.relay_nonce,r->host_nonce,16);memcpy(p.target_uid,s.uid,5);
  char sentence[GNSS_RELAY_GGA_BYTES];uint32_t tow=0;uint64_t received=0;
  int n=gnss_relay_gga(r,now,sentence,sizeof(sentence),&tow,&received);
  if(n>0 && n<=128 && now>=received && now-received<=1500000U) {
    p.pvt_valid=1;p.pvt_itow_ms=tow;p.pvt_received_tick_us=received;
    p.pvt_receive_age_ms=(uint16_t)((now-received)/1000U);
    p.gga.size=(uint16_t)n;memcpy(p.gga.bytes,sentence,(size_t)n);
  }
  uint8_t bytes[WIRE_PAYLOAD_GNSS_GGA_BYTES];
  size_t length=wire_schema_encode_gnss_gga(bytes,sizeof(bytes),&p);
  if(length && w->send && w->send(WIRE_KIND_GNSS_GGA,bytes,length,0,0,w->user)) {
    w->last_gga_valid=p.pvt_valid;w->gga_revocation_pending=0;return 1;
  }
  return 0;
}
static void add_saturating(uint32_t *counter,uint32_t n)
{ *counter=UINT32_MAX-*counter<n?UINT32_MAX:*counter+n; }
/* Keep the current period due until admission succeeds, coalescing older
 * periods explicitly. Retry spacing bounds encode/admission work under load. */
static void periodic(gnss_relay_wire_t *w,uint64_t now,uint32_t ms,uint8_t gga)
{
  uint32_t *next=gga?&w->next_gga_ms:&w->next_status_ms;
  uint32_t *last=gga?&w->last_gga_attempt_ms:&w->last_status_attempt_ms;
  uint8_t *attempted=gga?&w->gga_attempted:&w->status_attempted;
  if(*attempted && (uint32_t)(ms-*last)<5U)return;
  uint32_t candidate=*next,skipped=0,period=gga?1000U:500U;
  if(!runtime_due(ms,&candidate,period,&skipped))return;
  add_saturating(gga?&w->gga_skipped:&w->status_skipped,skipped);
  *attempted=1;*last=ms;
  if(gga?report_gga(w,now):report_status(w,now))*next=candidate;
  else {
    *next=candidate-period;
    add_saturating(gga?&w->gga_deferred:&w->status_deferred,1);
  }
}
void gnss_relay_wire_service(gnss_relay_wire_t *w,uint64_t now,uint32_t ms)
{
  gnss_relay_status_t s=gnss_relay_status(w->relay,now);
  if(s.frame_id && nonzero(w->frame_boot,16) && !memcmp(w->frame_boot,w->session->boot_id,16) &&
      (s.tx_completed!=w->observed_completed ||
       (s.tx_failed!=w->observed_failed && w->observed_state==GNSS_RELAY_SENDING) ||
      (s.state!=w->observed_state && s.frame_id==w->observed_frame_id))) {
    if(s.state==GNSS_RELAY_COMPLETE || s.state==GNSS_RELAY_SENDING || s.state==GNSS_RELAY_QUEUED)
      ack(w,s.frame_nonce,s.frame_target_epoch,s.frame_id,s.state,s.reason,(uint16_t)s.next_offset,s.credit_bytes);
    else if(s.tx_failed!=w->observed_failed)
      ack(w,s.frame_nonce,s.frame_target_epoch,s.frame_id,5,s.reason,0,0);
  }
  w->observed_completed=s.tx_completed;w->observed_failed=s.tx_failed;
  w->observed_frame_id=s.frame_id;w->observed_state=s.state;
  if(w->ack_pending && (!w->ack_attempted || (uint32_t)(ms-w->last_ack_attempt_ms)>=5U)) {
    uint8_t bytes[WIRE_PAYLOAD_GNSS_RELAY_ACK_BYTES];
    size_t n=wire_schema_encode_gnss_relay_ack(bytes,sizeof(bytes),&w->pending_ack);
    w->ack_attempted=1;w->last_ack_attempt_ms=ms;
    if(n && w->send && w->send(WIRE_KIND_GNSS_RELAY_ACK,bytes,n,w->pending_id,1,w->user))w->ack_pending=0;
  }
  if(w->last_gga_valid && w->relay->open && s.target_source<2U) {
    const gnss_relay_receiver_t *v=&w->relay->receiver[s.target_source];
    if(!s.target_ready || !v->pvt_valid || now<v->pvt_received_us || now-v->pvt_received_us>1500000U) {
      /* Keep revocation due across failed normal admission. */
      if(!w->gga_revocation_pending) {
        w->gga_revocation_pending=1;w->gga_attempted=0;
        if((int32_t)(ms-w->next_gga_ms)<0)w->next_gga_ms=ms;
      }
    }
  }
  periodic(w,now,ms,0);periodic(w,now,ms,1);
}
