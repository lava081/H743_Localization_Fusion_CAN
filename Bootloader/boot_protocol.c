#include "boot_protocol.h"
#include <string.h>
uint32_t boot_get_u32(const uint8_t *p)
{return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
void boot_put_u32(uint8_t *p,uint32_t v)
{for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(i*8U));}
uint32_t boot_crc32c(const void *data,size_t n)
{
  const uint8_t *p=data;uint32_t crc=UINT32_MAX;
  for(size_t i=0;i<n;i++) {crc^=p[i];for(unsigned j=0;j<8;j++)crc=(crc>>1)^((0U-(crc&1U))&UINT32_C(0x82f63b78));}
  return ~crc;
}
uint32_t boot_slot_origin(uint8_t slot)
{return slot==1?BOOT_A_ORIGIN:slot==2?BOOT_B_ORIGIN:0;}
uint32_t boot_slot_bytes(uint8_t slot)
{return slot==1?BOOT_A_BYTES:slot==2?BOOT_B_BYTES:0;}
int boot_vector_valid(uint32_t origin,uint32_t length,uint32_t msp,uint32_t reset)
{
  int ram=(msp>0x20000000U && msp<=0x20020000U) ||
    (msp>0x24000000U && msp<=0x24080000U) ||
    (msp>0x30000000U && msp<=0x30048000U) ||
    (msp>0x38000000U && msp<=0x38010000U);
  uint32_t pc=reset&~1U;
  return ram && !(msp&7U) && (reset&1U) && length>=8 &&
    origin<=UINT32_MAX-length && pc>=origin+8U && pc<origin+length;
}
size_t boot_packet_encode(uint8_t *out,size_t capacity,const boot_packet_t *p)
{
  if(!out || !p || p->length>BOOT_MAX_PAYLOAD)return 0;
  size_t n=BOOT_HEADER_BYTES+p->length+4U;
  if(capacity<n)return 0;
  memset(out,0,BOOT_HEADER_BYTES);memcpy(out,"H7BL",4);out[4]=1;out[5]=p->opcode;out[6]=p->slot;out[7]=p->status;
  boot_put_u32(out+8,p->sequence);out[12]=(uint8_t)p->length;out[13]=(uint8_t)(p->length>>8);
  boot_put_u32(out+16,p->session);memcpy(out+20,p->payload,p->length);
  boot_put_u32(out+n-4U,boot_crc32c(out,n-4U));return n;
}
int boot_parser_feed(boot_parser_t *s,uint8_t byte,boot_packet_t *out)
{
  static const uint8_t magic[4]={'H','7','B','L'};
  if(s->used<4) {
    if(byte==magic[s->used])s->bytes[s->used++]=byte;
    else {s->used=byte==magic[0]?1U:0U;s->bytes[0]=byte;}
    return 0;
  }
  if(s->used>=sizeof(s->bytes)){s->used=0;s->needed=0;return 0;}
  s->bytes[s->used++]=byte;
  if(s->used==BOOT_HEADER_BYTES) {
    uint16_t n=(uint16_t)((unsigned)s->bytes[12]|(unsigned)s->bytes[13]<<8);
    if(s->bytes[4]!=1 || s->bytes[14] || s->bytes[15] || n>BOOT_MAX_PAYLOAD) {
      s->used=s->needed=0;return 0;
    }
    s->needed=(uint16_t)(BOOT_HEADER_BYTES+n+4U);
  }
  if(!s->needed || s->used<s->needed)return 0;
  uint16_t n=s->needed;s->used=s->needed=0;
  if(boot_get_u32(s->bytes+n-4U)!=boot_crc32c(s->bytes,n-4U))return -1;
  out->opcode=s->bytes[5];out->slot=s->bytes[6];out->status=s->bytes[7];
  out->sequence=boot_get_u32(s->bytes+8);out->session=boot_get_u32(s->bytes+16);
  out->length=(uint16_t)(n-BOOT_HEADER_BYTES-4U);memcpy(out->payload,s->bytes+20,out->length);return 1;
}
