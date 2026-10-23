#include "wire_session.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void){uint8_t nonce[16],payload[WIRE_PAYLOAD_PROBE_REPLY_BYTES],wire[774];
for(unsigned i=0;i<16;i++)nonce[i]=(uint8_t)(16+i);
wire_session_t s;wire_session_init(&s,nonce,1);
wire_session_tx_completed(&s,WIRE_KIND_HELLO);wire_session_tx_completed(&s,WIRE_KIND_CLOCK_REF);
wire_v3_frame_t request={.header={.kind=WIRE_KIND_PROBE_REQ,.attempt_sequence=100000}};
for(unsigned i=0;i<16;i++)request.header.boot_id[i]=(uint8_t)i;
wire_payload_probe_reply_t reply;
assert(wire_session_probe(&s,&request,1000,3600000000ULL,&reply));reply.m3_delta_us=200000;
wire_v3_header_t h=wire_session_reply_header(&s,request.header.attempt_sequence);
size_t n=wire_schema_encode_probe_reply(payload,sizeof(payload),&reply);assert(n);
n=wire_v3_encode(wire,sizeof(wire),&h,payload,n);assert(n==59);
static const uint8_t google_golden[]={0x16,0x03,0xf1,0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1a,0x1b,0x1c,0x1d,0x1e,0x1f,0xa0,0x86,0x01,0x03,0x0a,0x10,0x11,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,0x11,0x04,0xa4,0x93,0xd6,0x01,0x01,0x01,0x09,0x18,0xc0,0x9a,0x0c,0xd9,0xa0,0xf6,0x83,0x00};
assert(n==sizeof(google_golden) && !memcmp(wire,google_golden,n));
wire_payload_probe_reply_t decoded;
assert(wire_schema_decode_probe_reply(payload,31,&decoded));
assert(decoded.m2_tick_us==reply.m2_tick_us && decoded.m3_delta_us==200000 && !memcmp(decoded.echo_nonce,reply.echo_nonce,16));
assert(!wire_schema_decode_probe_reply(payload,27,&decoded));
reply.m3_delta_us=200001;assert(!wire_schema_encode_probe_reply(payload,sizeof(payload),&reply));
reply.m3_delta_us=0;n=wire_schema_encode_probe_reply(payload,sizeof(payload),&reply);assert(n==29);
assert(wire_schema_decode_probe_reply(payload,n,&decoded) && decoded.m3_delta_us==0);
uint8_t old_fixed[28]={0};assert(!wire_schema_decode_probe_reply(old_fixed,sizeof(old_fixed),&decoded));
reply.m2_tick_us=UINT64_MAX;reply.m3_delta_us=1;
assert(!wire_schema_encode_probe_reply(payload,sizeof(payload),&reply));
/* A seed cannot use a request merely admitted to the queue. */
wire_session_probe_bind(&s,9,7,reply.m2_tick_us=3600000000ULL);
wire_payload_coarse_utc_seed_t seed={.utc_lower_ns=1790000000200000000LL,.interval_width_ns=100000000};
memcpy(seed.echo_host_nonce,request.header.boot_id,16);
wire_v3_frame_t sf={.header={.kind=WIRE_KIND_COARSE_UTC_SEED,.attempt_sequence=100000}};
memcpy(sf.header.boot_id,nonce,16);wire_probe_ledger_t ledger;
assert(!wire_session_seed_take(&s,&sf,&seed,3600100000ULL,9,7,&ledger));
wire_session_probe_delivered(&s,100001,3600000000ULL);
assert(!wire_session_seed_take(&s,&sf,&seed,3600100000ULL,9,7,&ledger));
wire_session_probe_delivered(&s,100000,3600000000ULL);
sf.header.attempt_sequence++;assert(!wire_session_seed_take(&s,&sf,&seed,3600100000ULL,9,7,&ledger));sf.header.attempt_sequence--;
seed.echo_host_nonce[0]^=1;assert(!wire_session_seed_take(&s,&sf,&seed,3600100000ULL,9,7,&ledger));seed.echo_host_nonce[0]^=1;
/* A newer same-host request ID does not block the exact accepted ledger. */
s.last_request_id=100005;
assert(wire_session_seed_take(&s,&sf,&seed,3600100000ULL,9,7,&ledger));
assert(ledger.m2_us==3600000000ULL && ledger.source_epoch==9 && ledger.config_epoch==7);
assert(!wire_session_seed_take(&s,&sf,&seed,3600100001ULL,9,7,&ledger));
wire_session_probe_bind(&s,9,7,3601000000ULL);wire_session_probe_delivered(&s,100005,3601000000ULL);sf.header.attempt_sequence=100005;
assert(!wire_session_seed_take(&s,&sf,&seed,3602500001ULL,9,7,&ledger));
wire_session_probe_bind(&s,9,7,3603000000ULL);wire_session_probe_delivered(&s,100005,3603000000ULL);
assert(!wire_session_seed_take(&s,&sf,&seed,3603100000ULL,10,7,&ledger));
wire_session_probe_bind(&s,9,7,3603000000ULL);wire_session_probe_delivered(&s,100005,3603000000ULL);
s.boot_valid=0;assert(!wire_session_seed_take(&s,&sf,&seed,3603100000ULL,9,7,&ledger));s.boot_valid=1;
memset(s.boot_id,0,16);memset(sf.header.boot_id,0,16);assert(!wire_session_seed_take(&s,&sf,&seed,3603100000ULL,9,7,&ledger));
puts("probe v3: Google Protobuf59B golden, explicit zero presence, missing required, delta cap and no fixed fallback passed");
return 0;}
