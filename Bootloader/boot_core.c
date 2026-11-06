#include "boot_core.h"
#include <string.h>
/* Manifest flash word: magic/layout/slot/origin/length/imageCRC/length inverse/
 * CRC32C(first28B). Only written once, after image readback and vector checks. */
static uint32_t image_crc(const boot_flash_ops_t *f,uint32_t address,uint32_t length,int *ok)
{
  uint8_t p[128];uint32_t crc=UINT32_MAX;*ok=1;
  while(length) {
    size_t n=length>sizeof(p)?sizeof(p):length;
    if(!f->read(address,p,n,f->user)){*ok=0;return 0;}
    for(size_t i=0;i<n;i++) {crc^=p[i];for(unsigned j=0;j<8;j++)crc=(crc>>1)^((0U-(crc&1U))&0x82f63b78U);}
    address+=(uint32_t)n;length-=(uint32_t)n;
  }
  return ~crc;
}
static int vector(const boot_flash_ops_t *f,uint32_t origin,uint32_t length)
{
  uint8_t p[8];return f->read(origin,p,sizeof(p),f->user) &&
    boot_vector_valid(origin,length,boot_get_u32(p),boot_get_u32(p+4));
}
int boot_image_valid(const boot_flash_ops_t *f,uint8_t slot)
{
  uint32_t origin=boot_slot_origin(slot),bytes=boot_slot_bytes(slot);uint8_t m[32];int ok;
  if(!origin || !f || !f->read || !f->read(origin+bytes-32U,m,32,f->user))return 0;
  uint32_t length=boot_get_u32(m+16);
  if(boot_get_u32(m)!=BOOT_MANIFEST_MAGIC || boot_get_u32(m+4)!=BOOT_LAYOUT_VERSION ||
      boot_get_u32(m+8)!=slot || boot_get_u32(m+12)!=origin || length<8 || length>bytes-32U ||
      boot_get_u32(m+24)!=~length || boot_get_u32(m+28)!=boot_crc32c(m,28) || !vector(f,origin,length))return 0;
  uint32_t crc=image_crc(f,origin,length,&ok);return ok && crc==boot_get_u32(m+20);
}
void boot_core_init(boot_core_t *s,const boot_flash_ops_t *f,uint32_t session)
{memset(s,0,sizeof(*s));s->flash=*f;s->session=session?session:1;s->next_sequence=1;}
static uint8_t begin(boot_core_t *s,const boot_packet_t *q)
{
  uint32_t origin=boot_slot_origin(q->slot),bytes=boot_slot_bytes(q->slot);
  if(!origin)return BOOT_ERR_SLOT;
  if(q->length!=8)return BOOT_ERR_LENGTH;
  uint32_t length=boot_get_u32(q->payload);
  if(length<8 || length>bytes-32U)return BOOT_ERR_RANGE;
  if(s->receiving || s->faulted)return BOOT_ERR_STATE;
  s->claimed=1;s->selected=q->slot;s->image_length=length;s->image_crc=boot_get_u32(q->payload+4);
  s->offset=0;s->run_slot=0;
  /* Erase manifest sector FIRST. Never program0 over an existing ECC word.
   * Once any payload sector is erased, no stale valid commit can remain. */
  uint32_t last=origin+bytes-BOOT_SECTOR_BYTES;
  if(!s->flash.erase(last,s->flash.user)){s->faulted=1;return BOOT_ERR_FLASH;}
  for(uint32_t address=origin;address<last;address+=BOOT_SECTOR_BYTES)
    if(!s->flash.erase(address,s->flash.user)){s->faulted=1;return BOOT_ERR_FLASH;}
  s->receiving=1;return BOOT_OK;
}
static uint8_t data(boot_core_t *s,const boot_packet_t *q)
{
  if(!s->receiving || s->faulted || q->slot!=s->selected)return BOOT_ERR_STATE;
  if(q->length<=4 || q->length>4U+BOOT_DATA_BYTES)return BOOT_ERR_LENGTH;
  uint32_t offset=boot_get_u32(q->payload),n=q->length-4U;
  if(offset!=s->offset || (offset&31U) || n>s->image_length-offset ||
      ((n&31U) && offset+n!=s->image_length))return BOOT_ERR_RANGE;
  uint32_t origin=boot_slot_origin(s->selected);
  for(uint32_t i=0;i<n;i+=32U) {
    uint8_t word[32];memset(word,0xff,sizeof(word));uint32_t part=n-i>32U?32U:n-i;
    memcpy(word,q->payload+4U+i,part);
    if(!s->flash.program(origin+offset+i,word,s->flash.user)){s->faulted=1;return BOOT_ERR_FLASH;}
    uint8_t actual[32];
    if(!s->flash.read(origin+offset+i,actual,sizeof(actual),s->flash.user) || memcmp(actual,word,32)) {
      s->faulted=1;return BOOT_ERR_FLASH;
    }
  }
  s->offset+=n;return BOOT_OK;
}
static uint8_t commit(boot_core_t *s,const boot_packet_t *q)
{
  if(q->length)return BOOT_ERR_LENGTH;
  if(!s->receiving || s->faulted || q->slot!=s->selected || s->offset!=s->image_length)return BOOT_ERR_STATE;
  uint32_t origin=boot_slot_origin(s->selected);int ok;
  uint32_t crc=image_crc(&s->flash,origin,s->image_length,&ok);
  if(!ok || crc!=s->image_crc){s->faulted=1;return BOOT_ERR_CRC;}
  if(!vector(&s->flash,origin,s->image_length)){s->faulted=1;return BOOT_ERR_VECTOR;}
  uint8_t m[32];boot_put_u32(m,BOOT_MANIFEST_MAGIC);boot_put_u32(m+4,1);
  boot_put_u32(m+8,s->selected);boot_put_u32(m+12,origin);boot_put_u32(m+16,s->image_length);
  boot_put_u32(m+20,crc);boot_put_u32(m+24,~s->image_length);boot_put_u32(m+28,boot_crc32c(m,28));
  if(!s->flash.program(origin+boot_slot_bytes(s->selected)-32U,m,s->flash.user) ||
      !boot_image_valid(&s->flash,s->selected)){s->faulted=1;return BOOT_ERR_FLASH;}
  s->receiving=0;s->run_slot=0;return BOOT_OK;
}
void boot_core_handle(boot_core_t *s,const boot_packet_t *q,boot_packet_t *r)
{
  memset(r,0,sizeof(*r));r->opcode=q->opcode|0x80U;r->slot=q->slot;
  r->sequence=q->sequence;r->session=s->session;
  if(q->status || q->length>BOOT_MAX_PAYLOAD || (q->opcode&0x80U)){r->status=BOOT_ERR_FRAME;return;}
  if(q->opcode==BOOT_INFO) {
    if(q->slot || q->session || q->length){r->status=BOOT_ERR_FRAME;return;}
    s->claimed=1;r->length=44;
    uint32_t flags=(s->receiving?1U:0U)|(s->faulted?2U:0U)|(s->run_slot?4U:0U);
    uint32_t info[11]={BOOT_LAYOUT_VERSION,s->session,BOOT_A_ORIGIN,BOOT_A_BYTES-32U,
      BOOT_B_ORIGIN,BOOT_B_BYTES-32U,BOOT_DATA_BYTES,s->next_sequence,flags,s->selected,s->offset};
    for(unsigned i=0;i<11;i++)boot_put_u32(r->payload+4U*i,info[i]);
    return;
  }
  if(q->session!=s->session){r->status=BOOT_ERR_SESSION;return;}
  uint8_t encoded[BOOT_MAX_FRAME];size_t bytes=boot_packet_encode(encoded,sizeof(encoded),q);
  uint32_t fingerprint=boot_crc32c(encoded,bytes-4U);
  if(s->have_last && q->sequence==s->last_sequence) {
    if(fingerprint==s->last_fingerprint)*r=s->cached;else r->status=BOOT_ERR_SEQUENCE;
    return;
  }
  if(q->sequence!=s->next_sequence || !q->sequence){r->status=BOOT_ERR_SEQUENCE;return;}
  if(q->opcode==BOOT_BEGIN)r->status=begin(s,q);
  else if(q->opcode==BOOT_DATA)r->status=data(s,q);
  else if(q->opcode==BOOT_COMMIT)r->status=commit(s,q);
  else if(q->opcode==BOOT_RUN) {
    if(q->length)r->status=BOOT_ERR_LENGTH;
    else if(!boot_slot_origin(q->slot))r->status=BOOT_ERR_SLOT;
    else if(s->receiving || s->faulted)r->status=BOOT_ERR_STATE;
    else if(!boot_image_valid(&s->flash,q->slot))r->status=BOOT_ERR_IMAGE;
    else {s->claimed=1;s->run_slot=q->slot;}
  } else if(q->opcode==BOOT_ABORT) {
    if(q->length)r->status=BOOT_ERR_LENGTH;
    else if(q->slot)r->status=BOOT_ERR_SLOT;
    else {
      /* End only the current operation. Never erase, reset the boot session
       * or rewind the monotonic request sequence. A new BEGIN erases before
       * any reprogramming; partial/committed slot contents are preserved. */
      s->receiving=s->faulted=s->selected=s->run_slot=0;
      s->image_length=s->image_crc=s->offset=0;s->claimed=1;
    }
  } else r->status=BOOT_ERR_FRAME;
  s->last_sequence=q->sequence;s->last_fingerprint=fingerprint;s->cached=*r;s->have_last=1;
  if(s->next_sequence==UINT32_MAX)s->faulted=1;else s->next_sequence++;
}

int boot_default_due(const boot_core_t *s,uint8_t requested,uint32_t entered,
  uint32_t last_activity,uint32_t now)
{
  if(s->selected)return 0;
  uint32_t limit=requested || s->claimed?30000U:1500U;
  uint32_t age=now-(s->claimed?last_activity:entered);
  return age<UINT32_C(0x80000000) && age>=limit;
}

void boot_default_rejected(boot_core_t *s)
{if(!s->selected)s->claimed=0;}

uint8_t boot_run_after_tc(const boot_core_t *s,const boot_packet_t *q,
  const boot_packet_t *r,uint8_t ok)
{
  if(!s || !q || !r || !ok || !s->have_last || !s->run_slot || q->opcode!=BOOT_RUN ||
      q->status || q->length || r->opcode!=(BOOT_RUN|0x80U) || r->status || r->length ||
      q->slot!=s->run_slot || r->slot!=q->slot || q->session!=s->session ||
      r->session!=s->session || q->sequence!=s->last_sequence || r->sequence!=q->sequence ||
      s->cached.opcode!=r->opcode || s->cached.slot!=r->slot || s->cached.status ||
      s->cached.sequence!=r->sequence || s->cached.session!=r->session)return 0;
  return s->run_slot;
}
