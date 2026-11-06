/* USART1 canonical contract: main repository protocol/h743/v3/h743.proto.
 * Generated typed payload/codec: App/protocol/wire_schema_generated.h, wire_pb_codec.c. */
#include "wire_v3.h"
#include <string.h>

size_t wire_v3_header_bytes(uint8_t kind)
{ return ((kind>=240U && kind<=246U) || kind==248U || kind==249U || kind==250U)?WIRE_V3_PROBE_HEADER_BYTES:WIRE_V3_HEADER_BYTES; }

uint16_t wire_v3_read_u16(const uint8_t *p)
{ return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1]<<8)); }
uint32_t wire_v3_read_u32(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24; }
uint64_t wire_v3_read_u64(const uint8_t *p)
{ return wire_v3_read_u32(p) | (uint64_t)wire_v3_read_u32(p+4)<<32; }
void wire_v3_write_u16(uint8_t *p,uint16_t v)
{ p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8); }
void wire_v3_write_u32(uint8_t *p,uint32_t v)
{ for (unsigned i=0;i<4U;++i) p[i]=(uint8_t)(v>>(8U*i)); }
void wire_v3_write_u64(uint8_t *p,uint64_t v)
{ wire_v3_write_u32(p,(uint32_t)v);wire_v3_write_u32(p+4,(uint32_t)(v>>32)); }

uint32_t wire_v3_crc32c(const uint8_t *data,size_t length)
{
  /* Reflected Castagnoli, two bounded nibble steps per byte. */
  static const uint32_t table[16]={
    0x00000000U,0x105ec76fU,0x20bd8edeU,0x30e349b1U,
    0x417b1dbcU,0x5125dad3U,0x61c69362U,0x7198540dU,
    0x82f63b78U,0x92a8fc17U,0xa24bb5a6U,0xb21572c9U,
    0xc38d26c4U,0xd3d3e1abU,0xe330a81aU,0xf36e6f75U};
  uint32_t crc=UINT32_MAX;
  if (!data && length) return 0U;
  for (size_t i=0;i<length;++i) {
    crc^=data[i];crc=(crc>>4)^table[crc&15U];crc=(crc>>4)^table[crc&15U];
  }
  return crc^UINT32_MAX;
}

static size_t cobs_encode(uint8_t *out,size_t cap,const uint8_t *raw,size_t n)
{
  size_t used=1U,code_position=0U;
  uint8_t code=1U;
  if (cap<2U) return 0U;
  for (size_t i=0;i<n;++i) {
    if (!raw[i]) {
      out[code_position]=code;code=1U;code_position=used;
      if (used>=cap) return 0U;
      ++used;
    } else {
      if (used>=cap) return 0U;
      out[used++]=raw[i];++code;
      if (code==255U) {
        out[code_position]=code;code=1U;code_position=used;
        if (used>=cap) return 0U;
        ++used;
      }
    }
  }
  out[code_position]=code;
  if (used>=cap) return 0U;
  out[used++]=0U;return used;
}

size_t wire_v3_encode(uint8_t *out,size_t cap,const wire_v3_header_t *h,
                       const uint8_t *payload,size_t length)
{
  uint8_t raw[WIRE_V3_RAW_CAPACITY];
  if(!h)return 0;
  size_t header=wire_v3_header_bytes(h->kind),n=header+length;
  if (!out || !h->kind || length>WIRE_V3_RAW_CAPACITY-header-WIRE_V3_CRC_BYTES ||
      (!payload && length)) return 0U;
  raw[0]=WIRE_V3_VERSION;raw[1]=h->kind;
  memcpy(raw+2,h->boot_id,16U);wire_v3_write_u32(raw+18,h->attempt_sequence);
  if(header==WIRE_V3_HEADER_BYTES)wire_v3_write_u64(raw+22,h->clock_us);
  if (length) memcpy(raw+header,payload,length);
  wire_v3_write_u32(raw+n,wire_v3_crc32c(raw,n));n+=WIRE_V3_CRC_BYTES;
  return cobs_encode(out,cap,raw,n);
}

int wire_v3_decode(const uint8_t *encoded,size_t length,uint8_t *raw,
                    size_t cap,wire_v3_frame_t *frame)
{
  size_t in=0U,n=0U;
  if (!encoded || !raw || !frame || !length ||
      length>=WIRE_V3_ENCODED_CAPACITY) return 0;
  /* Delimiter is consumed by the stream parser, not part of this argument. */
  while (in<length) {
    uint8_t code=encoded[in++];
    if (!code || (size_t)(code-1U)>length-in) return 0;
    for (unsigned j=1U;j<code;++j) {
      if (n>=cap || !encoded[in]) return 0;
      raw[n++]=encoded[in++];
    }
    if (code!=255U && in<length) {
      if (n>=cap) return 0;
      raw[n++]=0U;
    }
  }
  if(n<WIRE_V3_PROBE_HEADER_BYTES+WIRE_V3_CRC_BYTES)return 0;
  size_t header=wire_v3_header_bytes(raw[1]);
  if (n<header+WIRE_V3_CRC_BYTES || n>WIRE_V3_RAW_CAPACITY ||
      raw[0]!=WIRE_V3_VERSION || !raw[1] ||
      wire_v3_read_u32(raw+n-WIRE_V3_CRC_BYTES)!=wire_v3_crc32c(raw,n-WIRE_V3_CRC_BYTES)) return 0;
  frame->header.kind=raw[1];memcpy(frame->header.boot_id,raw+2,16U);
  frame->header.attempt_sequence=wire_v3_read_u32(raw+18);
  frame->header.clock_us=header==WIRE_V3_HEADER_BYTES?wire_v3_read_u64(raw+22):0;
  frame->payload_length=(uint16_t)(n-header-WIRE_V3_CRC_BYTES);frame->payload=raw+header;
  return 1;
}
void wire_v3_stream_init(wire_v3_stream_t *s)
{ if(s) memset(s,0,sizeof(*s)); }
int wire_v3_stream_feed(wire_v3_stream_t *s,uint8_t byte,wire_v3_frame_t *frame)
{
  if (!s || !frame) return 0;
  if (!byte) {
    int valid=0;
    if (s->discarding) s->discarding=0U;
    else if (s->used) {
      valid=wire_v3_decode(s->encoded,s->used,s->raw,sizeof(s->raw),frame);
      if (valid) ++s->accepted;else ++s->rejected;
    }
    s->used=0U;return valid;
  }
  if (!s->discarding) {
    if (s->used>=sizeof(s->encoded)-1U) {
      s->used=0U;s->discarding=1U;++s->oversize;++s->rejected;
    } else s->encoded[s->used++]=byte;
  }
  return 0;
}

int wire_v3_stream_feed_bounded(wire_v3_stream_t *s,uint8_t byte,uint16_t max_encoded,
  wire_v3_frame_t *frame)
{
  if(!s || !max_encoded)return 0;
  if(byte && s->used>=max_encoded && !s->discarding) {
    s->used=0;s->discarding=1;s->oversize++;s->rejected++;
  }
  return wire_v3_stream_feed(s,byte,frame);
}
