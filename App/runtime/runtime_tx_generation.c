#include "runtime_tx_generation.h"
#include <string.h>
_Static_assert(RUNTIME_GENERATION_WIRE_BYTES<=RUNTIME_LOCALIZATION_RESERVE_BYTES,"generation credit reservation too small");
_Static_assert(RUNTIME_GENERATION_WIRE_BYTES<=RUNTIME_TX_BURST_BYTES,"generation must fit finite burst credit");
_Static_assert(RUNTIME_LOC_WIRE_BYTES>=WIRE_PAYLOAD_LOCALIZATION_BYTES+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES+2U,"LOC bound changed");
_Static_assert(RUNTIME_CLOCK_REF_WIRE_BYTES>=WIRE_PAYLOAD_CLOCK_REF_BYTES+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES+2U,"CLOCK_REF bound changed");
_Static_assert(RUNTIME_REF_LOC_WIRE_BYTES<=RUNTIME_TX_MAX_BYTES,"prefixed slot exceeds queue storage");
_Static_assert(RUNTIME_HEAD_WIRE_BYTES>=WIRE_PAYLOAD_HEADING_FUSION_BYTES+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES+2U,"HEAD bound changed");
_Static_assert(RUNTIME_TIMED_WIRE_BYTES>=WIRE_PAYLOAD_TIMED_STATE_BYTES+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES+4U,"TIMED bound changed");
int runtime_tx_generation_offer(runtime_tx_generation_t *g,runtime_tx_queue_t *q,
 const uint8_t *loc,size_t nl,const uint8_t *timed,size_t nt,const uint8_t *head,size_t nh,uint32_t now,uint8_t prefix_kind)
{
 if(g->pending){g->expired_generations++;q->stale_drops+=3U;g->pending=0;}
 if(!loc||!timed||!head||!nl||nl>sizeof(g->loc)||!nt||nt>sizeof(g->timed)||!nh||nh>sizeof(g->heading)||
    (prefix_kind!=0 && prefix_kind!=WIRE_KIND_CLOCK_REF)||(!prefix_kind && nl>RUNTIME_LOC_WIRE_BYTES)) {
  g->invalid_generations++;q->invalid_drops+=3U;return 0;
 }
 memcpy(g->loc,loc,nl);memcpy(g->timed,timed,nt);memcpy(g->heading,head,nh);
 g->length[0]=(uint16_t)nl;g->length[1]=(uint16_t)nt;g->length[2]=(uint16_t)nh;
 g->born_ms=now;g->prefix_kind=prefix_kind;g->pending=1;return 1;
}
int runtime_tx_generation_admit(runtime_tx_generation_t *g,runtime_tx_queue_t *q,uint32_t now)
{
 if(!g->pending)return 0;
 if((uint32_t)(now-g->born_ms)>=RUNTIME_GENERATION_DEADLINE_MS) {
  g->pending=0;g->expired_generations++;q->stale_drops+=3U;return 0;
 }
 uint8_t group=(uint8_t)(g->next_group+1U);if(!group)group=1U;
 runtime_tx_item_t items[3]={{g->loc,g->length[0],WIRE_KIND_LOCALIZATION,group},
  {g->timed,g->length[1],WIRE_KIND_TIMED_STATE,group},
  {g->heading,g->length[2],WIRE_KIND_HEADING_FUSION,group}};
 int accepted=runtime_tx_try_batch(q,items,3U,now,0);
 if(accepted)for(unsigned i=0;i<3U;i++) {
  runtime_tx_slot_t *slot=&q->slots[(q->head+RUNTIME_TX_SLOTS-3U+i)%RUNTIME_TX_SLOTS];
  slot->enqueued_ms=g->born_ms;slot->prefix_kind=i?0:g->prefix_kind;
 }
 if(accepted){g->pending=0;g->next_group=group;}return accepted;
}
void runtime_tx_generation_cancel(runtime_tx_generation_t *g,runtime_tx_queue_t *q)
{
 if(g->pending){g->cancelled_generations++;q->stale_drops+=3U;g->pending=0;}
 g->active_group=0;
}
int runtime_tx_generation_start(runtime_tx_generation_t *g,const runtime_tx_slot_t *slot,uint64_t now)
{
 if(slot->group && slot->kind==WIRE_KIND_LOCALIZATION) {
  g->active_group=slot->group;g->loc_started_us=now;
 }
 /* Once LOC starts, do not manufacture a partial generation by timing out
  * its TIMED/HEAD tail. Pairing latency is measured, never hidden by drops. */
 return 1;
}
void runtime_tx_generation_completed(runtime_tx_generation_t *g,const runtime_tx_slot_t *slot,uint64_t now)
{
 if(slot->group && slot->group==g->active_group && slot->kind==WIRE_KIND_TIMED_STATE &&
   (now<g->loc_started_us||now-g->loc_started_us>RUNTIME_PAIR_DEADLINE_US))g->pair_deadline_misses++;
}
int runtime_probe_offer(runtime_probe_pending_t *p,runtime_tx_queue_t *q,
 const wire_v3_header_t *h,const wire_payload_probe_reply_t *reply,uint32_t now)
{
 if(!h||!reply||h->kind!=WIRE_KIND_PROBE_REPLY||reply->m3_delta_us) {q->invalid_drops++;return 0;}
 if(p->pending){p->superseded++;q->stale_drops++;}
 /* Main-owned internal metadata, NOT a wire frame. Reserve the maximum59B
  * wire credit; actual emitted reply is57..59B. No schema fields are changed. */
 memset(p->data,0,sizeof(p->data));memcpy(p->data,h->boot_id,16);
 wire_v3_write_u32(p->data+16,h->attempt_sequence);memcpy(p->data+20,reply->echo_nonce,16);
 wire_v3_write_u64(p->data+36,reply->m2_tick_us);p->born_ms=now;p->pending=1;return 1;
}
int runtime_probe_admit(runtime_probe_pending_t *p,runtime_tx_queue_t *q,uint32_t now)
{
 if(!p->pending)return 0;
 if((uint32_t)(now-p->born_ms)>=200U){p->pending=0;p->expired++;q->stale_drops++;return 0;}
 runtime_tx_item_t item={p->data,sizeof(p->data),WIRE_KIND_PROBE_REPLY,0};
 int accepted=runtime_tx_try_batch(q,&item,1U,now,1);
 if(accepted)p->pending=0;
 return accepted;
}
void runtime_probe_cancel(runtime_probe_pending_t *p,runtime_tx_queue_t *q)
{if(p->pending){p->pending=0;p->expired++;q->stale_drops++;}}
int runtime_probe_encode_head(runtime_tx_slot_t *slot,uint64_t now,uint32_t *id,uint64_t *m2)
{
 if(!slot||slot->kind!=WIRE_KIND_PROBE_REPLY||slot->length!=RUNTIME_PROBE_WIRE_BYTES||!id||!m2)return 0;
 wire_v3_header_t h={.kind=WIRE_KIND_PROBE_REPLY,.attempt_sequence=wire_v3_read_u32(slot->data+16)};
 memcpy(h.boot_id,slot->data,16);
 wire_payload_probe_reply_t reply={.m2_tick_us=wire_v3_read_u64(slot->data+36)};
 memcpy(reply.echo_nonce,slot->data+20,16);
 if(now<reply.m2_tick_us||now-reply.m2_tick_us>200000U)return 0;
 reply.m3_delta_us=(uint32_t)(now-reply.m2_tick_us);
 uint8_t payload[WIRE_PAYLOAD_PROBE_REPLY_BYTES],encoded[RUNTIME_PROBE_WIRE_BYTES];
 size_t n=wire_schema_encode_probe_reply(payload,sizeof(payload),&reply);
 if(!n)return 0;
 n=wire_v3_encode(encoded,sizeof(encoded),&h,payload,n);if(!n)return 0;
 memcpy(slot->data,encoded,n);slot->length=(uint16_t)n;*id=h.attempt_sequence;*m2=reply.m2_tick_us;return 1;
}
