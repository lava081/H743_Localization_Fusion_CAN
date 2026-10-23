#include "wire_v3.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t random_state=0x5eed1234U;
static uint8_t byte_random(void)
{ random_state=random_state*1664525U+1013904223U;return (uint8_t)(random_state>>24); }
int main(void)
{
  uint8_t p[WIRE_V3_PAYLOAD_CAPACITY],out[WIRE_V3_ENCODED_CAPACITY],raw[WIRE_V3_RAW_CAPACITY];
  wire_v3_header_t h={.kind=7U,.attempt_sequence=UINT32_MAX,.clock_us=0x1020304050607080ULL};
  wire_v3_frame_t f;
  wire_v3_stream_t s;
  assert(wire_v3_crc32c((const uint8_t *)"123456789",9U)==0xe3069283U);
  assert(wire_v3_crc32c(NULL,0U)==0U);
  for (unsigned j=0;j<16U;++j) h.boot_id[j]=(uint8_t)j;
  for (unsigned pattern=0;pattern<3U;++pattern) {
    for (size_t len=0;len<=sizeof(p);++len) {
      for(size_t j=0;j<len;++j) p[j]=pattern==0U?0U:(pattern==1U?255U:byte_random());
      size_t n=wire_v3_encode(out,sizeof(out),&h,p,len);
      assert(n && n<=sizeof(out) && out[n-1U]==0U);
      for(size_t j=0;j<n-1U;++j) assert(out[j]);
      assert(wire_v3_decode(out,n-1U,raw,sizeof(raw),&f));
      assert(f.header.kind==h.kind && f.header.attempt_sequence==UINT32_MAX);
      assert(f.header.clock_us==h.clock_us && !memcmp(f.header.boot_id,h.boot_id,16U));
      assert(f.payload_length==len && !memcmp(f.payload,p,len));
      assert(!wire_v3_encode(out,n-1U,&h,p,len));
    }
  }
  memset(p,0xa5,sizeof(p));
  size_t n=wire_v3_encode(out,sizeof(out),&h,p,sizeof(p));
  for(size_t j=0;j<n-1U;++j) {
    uint8_t b=out[j];out[j]^=1U;
    assert(!wire_v3_decode(out,n-1U,raw,sizeof(raw),&f));out[j]=b;
  }
  assert(!wire_v3_encode(out,sizeof(out),&h,p,sizeof(p)+1U));
  assert(!wire_v3_encode(out,sizeof(out),&h,NULL,1U));
  wire_v3_stream_init(&s);
  for(size_t j=0;j<sizeof(s.encoded)+10U;++j) assert(!wire_v3_stream_feed(&s,1U,&f));
  assert(s.oversize==1U && s.discarding);
  assert(!wire_v3_stream_feed(&s,0U,&f));
  for(size_t j=0;j<n;++j) assert(wire_v3_stream_feed(&s,out[j],&f)==(j==n-1U));
  assert(s.accepted==1U && s.rejected==1U && !s.discarding);
  h.kind=240;h.clock_us=UINT64_MAX;
  n=wire_v3_encode(out,sizeof(out),&h,NULL,0);
  assert(n==28 && wire_v3_header_bytes(240)==22);
  assert(wire_v3_decode(out,n-1,raw,sizeof(raw),&f));
  assert(f.header.clock_us==0 && f.payload_length==0 &&
    f.header.attempt_sequence==UINT32_MAX && !memcmp(f.header.boot_id,h.boot_id,16));
  h.kind=241;memset(p,0xa5,31);
  n=wire_v3_encode(out,sizeof(out),&h,p,31);
  assert(n==59 && wire_v3_decode(out,n-1,raw,sizeof(raw),&f));
  assert(f.header.clock_us==0 && f.payload_length==31);
  puts("wire_v3 bounded codec: CRC golden/max lengths/corruption/resynchronization passed");
  return 0;
}
