#include "../Bootloader/boot_core.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t flash[0x200000];
typedef struct {unsigned erases,programs;uint32_t erase_address[64],bad_read;int fail_erase;unsigned torn_program;} mock_t;
static mock_t m;
static int read_flash(uint32_t a,void *out,size_t n,void *user)
{
  mock_t *p=user;assert(a>=BOOT_A_ORIGIN && a<=BOOT_FLASH_END && n<=BOOT_FLASH_END-a);
  if(p->bad_read && a<=p->bad_read && n>p->bad_read-a)return 0;
  memcpy(out,flash+a-BOOT_FLASH_BASE,n);return 1;
}
static int erase(uint32_t a,void *user)
{
  mock_t *p=user;assert(a>=BOOT_A_ORIGIN && a<BOOT_FLASH_END && !(a&0x1ffffU));
  p->erase_address[p->erases++]=a;
  if(p->fail_erase==(int)p->erases)return 0;
  memset(flash+a-BOOT_FLASH_BASE,0xff,0x20000);return 1;
}
static int program(uint32_t a,const uint8_t bytes[32],void *user)
{
  mock_t *p=user;assert(a>=BOOT_A_ORIGIN && a<BOOT_FLASH_END && !(a&31U));p->programs++;
  uint8_t *out=flash+a-BOOT_FLASH_BASE;
  for(unsigned i=0;i<32;i++)assert(out[i]==0xff);
  memcpy(out,bytes,p->torn_program==p->programs?16:32);
  return p->torn_program!=p->programs;
}
static const boot_flash_ops_t ops={read_flash,erase,program,&m};
static void init(boot_core_t *s)
{memset(&m,0,sizeof(m));memset(flash,0xff,sizeof(flash));boot_core_init(s,&ops,0x57414e54);}
static boot_packet_t request(boot_core_t *s,uint8_t op,uint8_t slot,const void *p,uint16_t n)
{
  boot_packet_t q={.opcode=op,.slot=slot,.sequence=s->next_sequence,.session=s->session,.length=n},r;
  if(n)memcpy(q.payload,p,n);
  boot_core_handle(s,&q,&r);return r;
}
static void make_image(uint8_t *p,size_t n,uint8_t slot)
{
  memset(p,0x5a,n);boot_put_u32(p,0x24080000);boot_put_u32(p+4,boot_slot_origin(slot)+9U);
}
static void start(boot_core_t *s,uint8_t slot,const uint8_t *image,uint32_t n)
{uint8_t p[8];boot_put_u32(p,n);boot_put_u32(p+4,boot_crc32c(image,n));assert(request(s,BOOT_BEGIN,slot,p,8).status==0);}
static void send_image(boot_core_t *s,uint8_t slot,const uint8_t *image,uint32_t n)
{
  for(uint32_t i=0;i<n;) {
    uint8_t p[228];uint32_t part=n-i>224?224:n-i;boot_put_u32(p,i);memcpy(p+4,image+i,part);
    assert(request(s,BOOT_DATA,slot,p,(uint16_t)(part+4U)).status==0);i+=part;
  }
}
static void test_valid_slots_and_default(void)
{
  boot_core_t s;init(&s);uint8_t image[479];
  for(uint8_t slot=1;slot<=2;slot++) {
    boot_core_init(&s,&ops,0x57414e54);make_image(image,sizeof(image),slot);unsigned before=m.erases;
    start(&s,slot,image,sizeof(image));
    assert(m.erase_address[before]==boot_slot_origin(slot)+boot_slot_bytes(slot)-BOOT_SECTOR_BYTES);
    unsigned total=slot==1?13U:2U;assert(m.erases-before==total);
    assert(!boot_image_valid(&ops,slot));send_image(&s,slot,image,sizeof(image));
    assert(!boot_image_valid(&ops,slot));assert(request(&s,BOOT_COMMIT,slot,0,0).status==0);
    assert(!s.run_slot && boot_image_valid(&ops,slot));
    assert(!request(&s,BOOT_RUN,slot,0,0).status && s.run_slot==slot);
  }
  assert(boot_image_valid(&ops,1));assert(boot_image_valid(&ops,2));
  for(unsigned i=0;i<BOOT_SECTOR_BYTES;i++)assert(flash[i]==0xff);
  boot_core_init(&s,&ops,7);assert(!s.run_slot);
  assert(!boot_default_due(&s,0,0,0,1499) && boot_default_due(&s,0,0,0,1500));
  assert(!boot_default_due(&s,1,0,0,1500) && boot_default_due(&s,1,0,0,30000));
  s.claimed=1;assert(!boot_default_due(&s,0,0,1001,1000)); /* Oldnow vs newINFO. */
  assert(!boot_default_due(&s,0,0,UINT32_MAX-10U,5));
  assert(boot_default_due(&s,0,0,UINT32_MAX-10U,30000));
  s.selected=2;assert(!boot_default_due(&s,0,0,0,90000));
}
static void test_idempotence_and_gate(void)
{
  boot_core_t s;init(&s);uint8_t image[32],p[8];make_image(image,sizeof(image),2);
  boot_put_u32(p,sizeof(image));boot_put_u32(p+4,boot_crc32c(image,sizeof(image)));
  boot_packet_t q={.opcode=BOOT_BEGIN,.slot=2,.sequence=1,.session=s.session,.length=8},r;
  memcpy(q.payload,p,8);boot_core_handle(&s,&q,&r);assert(!r.status && m.erases==2);
  boot_core_handle(&s,&q,&r);assert(!r.status && m.erases==2);
  q.payload[0]^=1;boot_core_handle(&s,&q,&r);assert(r.status==BOOT_ERR_SEQUENCE && m.erases==2);
  q.payload[0]^=1;q.sequence=2;q.session^=1;boot_core_handle(&s,&q,&r);assert(r.status==BOOT_ERR_SESSION);
  q.session=s.session;q.sequence=8;boot_core_handle(&s,&q,&r);assert(r.status==BOOT_ERR_SEQUENCE);
  assert(request(&s,BOOT_COMMIT,2,0,0).status==BOOT_ERR_STATE && !s.run_slot);
  uint8_t data[36];boot_put_u32(data,32);memcpy(data+4,image,32);
  assert(request(&s,BOOT_DATA,2,data,36).status==BOOT_ERR_RANGE);
  assert(request(&s,BOOT_RUN,1,0,0).status==BOOT_ERR_STATE);
}
static void test_power_cut_and_crc(void)
{
  boot_core_t s;uint8_t image[257];
  for(unsigned cut=0;cut<4;cut++) {
    init(&s);make_image(image,sizeof(image),2);start(&s,2,image,sizeof(image));
    if(cut==1)m.torn_program=1;
    if(cut!=1)send_image(&s,2,image,sizeof(image));
    else {uint8_t p[36];boot_put_u32(p,0);memcpy(p+4,image,32);assert(request(&s,BOOT_DATA,2,p,36).status==BOOT_ERR_FLASH);}
    if(cut==2){flash[BOOT_B_ORIGIN-BOOT_FLASH_BASE+20]^=1;assert(request(&s,BOOT_COMMIT,2,0,0).status==BOOT_ERR_CRC);}
    if(cut==3){m.torn_program=m.programs+1;assert(request(&s,BOOT_COMMIT,2,0,0).status==BOOT_ERR_FLASH);}
    boot_core_init(&s,&ops,9);assert(!boot_image_valid(&ops,2));
  }
  init(&s);make_image(image,sizeof(image),1);start(&s,1,image,sizeof(image));send_image(&s,1,image,sizeof(image));
  assert(!request(&s,BOOT_COMMIT,1,0,0).status);
  assert(boot_image_valid(&ops,1));
  m.bad_read=BOOT_A_ORIGIN+BOOT_A_BYTES-32U;assert(!boot_image_valid(&ops,1));m.bad_read=0;
  boot_core_init(&s,&ops,9);m.fail_erase=(int)m.erases+2;
  uint8_t p[8];boot_put_u32(p,sizeof(image));boot_put_u32(p+4,boot_crc32c(image,sizeof(image)));
  assert(request(&s,BOOT_BEGIN,1,p,8).status==BOOT_ERR_FLASH);
  assert(!boot_image_valid(&ops,1)); /* Manifest erased before subsequent fault. */
}
static void test_limits_vectors_and_parser(void)
{
  boot_core_t s;init(&s);uint8_t p[8];boot_put_u32(p,BOOT_B_BYTES);boot_put_u32(p+4,0);
  assert(request(&s,BOOT_BEGIN,2,p,8).status==BOOT_ERR_RANGE && !m.erases);
  assert(request(&s,BOOT_BEGIN,0,p,8).status==BOOT_ERR_SLOT && !m.erases);
  assert(!boot_vector_valid(BOOT_B_ORIGIN,32,0xffffffff,BOOT_B_ORIGIN+9));
  assert(!boot_vector_valid(BOOT_B_ORIGIN,32,0x24080000,BOOT_A_ORIGIN+9));
  assert(!boot_vector_valid(BOOT_B_ORIGIN,32,0x24080000,BOOT_B_ORIGIN+8));
  assert(boot_vector_valid(BOOT_B_ORIGIN,32,0x24080000,BOOT_B_ORIGIN+9));
  assert(boot_crc32c("123456789",9)==0xe3069283U);
  boot_packet_t q={.opcode=BOOT_INFO,.sequence=123},r;uint8_t bytes[BOOT_MAX_FRAME];
  size_t n=boot_packet_encode(bytes,sizeof(bytes),&q);assert(n==24 && !boot_packet_encode(bytes,sizeof(bytes),0));
  boot_parser_t parser={0};
  for(unsigned i=0;i<1000;i++)assert(!boot_parser_feed(&parser,0xff,&r));
  for(size_t i=0;i<n;i++)assert(boot_parser_feed(&parser,bytes[i],&r)==(i+1==n));
  assert(r.opcode==BOOT_INFO && r.sequence==123);
  bytes[n-1]^=1;for(size_t i=0;i<n;i++)assert(boot_parser_feed(&parser,bytes[i],&r)==(i+1==n?-1:0));
  bytes[n-1]^=1;for(size_t i=0;i<n;i++)assert(boot_parser_feed(&parser,bytes[i],&r)==(i+1==n));
  boot_core_handle(&s,&q,&r);assert(r.length==44 && r.session==s.session && s.claimed);
  assert(boot_get_u32(r.payload+28)==s.next_sequence);
  assert(!boot_default_due(&s,0,100,1000,30999));
  assert(boot_default_due(&s,0,100,1000,31000));
  boot_default_rejected(&s);assert(!s.claimed); /* INFO-only lease expired: FAIL resumes. */
  const uint8_t expected[24]={0x48,0x37,0x42,0x4c,1,0xf0,1,11,0,0,0,0,0,0,0,0,0,0,0,0,0xbb,0xaa,0x84,0x83};
  boot_packet_t event={.opcode=BOOT_START_FAILED,.slot=1,.status=BOOT_ERR_IMAGE};
  assert(boot_packet_encode(bytes,sizeof(bytes),&event)==24 && !memcmp(bytes,expected,24));
}
static void test_new_client_info_abort_and_recovery(void)
{
  boot_core_t s;init(&s);uint8_t a[64],b[64];
  make_image(a,sizeof(a),1);start(&s,1,a,sizeof(a));send_image(&s,1,a,sizeof(a));
  assert(!request(&s,BOOT_COMMIT,1,0,0).status && boot_image_valid(&ops,1));
  make_image(b,sizeof(b),2);start(&s,2,b,sizeof(b));
  /* A second process obtains the live next sequence without resetting it. */
  boot_packet_t info={.opcode=BOOT_INFO},r;
  boot_core_handle(&s,&info,&r);assert(r.length==44);
  assert(boot_get_u32(r.payload+28)==s.next_sequence && (boot_get_u32(r.payload+32)&1U));
  assert(boot_get_u32(r.payload+36)==2 && !boot_get_u32(r.payload+40));
  uint32_t next=s.next_sequence,session=s.session;unsigned erased=m.erases,programmed=m.programs;
  boot_packet_t abort={.opcode=BOOT_ABORT,.session=session,.sequence=next};
  boot_core_handle(&s,&abort,&r);assert(!r.status);
  assert(!s.receiving && !s.faulted && !s.selected && !s.offset && !s.image_length && !s.run_slot);
  assert(s.session==session && s.next_sequence==next+1U && m.erases==erased && m.programs==programmed);
  boot_core_handle(&s,&abort,&r);assert(!r.status && s.next_sequence==next+1U);
  assert(boot_image_valid(&ops,1));
  start(&s,2,b,sizeof(b));
  boot_core_handle(&s,&abort,&r);assert(r.status==BOOT_ERR_SEQUENCE && s.receiving && s.selected==2);
  /* A terminal B checksum failure can be explicitly aborted without touching A. */
  send_image(&s,2,b,sizeof(b));flash[BOOT_B_ORIGIN-BOOT_FLASH_BASE+20]^=1;
  assert(request(&s,BOOT_COMMIT,2,0,0).status==BOOT_ERR_CRC && s.faulted);
  boot_core_handle(&s,&info,&r);
  assert((boot_get_u32(r.payload+32)&3U)==3U && boot_get_u32(r.payload+40)==sizeof(b));
  assert(!request(&s,BOOT_ABORT,0,0,0).status && !s.faulted);
  assert(!request(&s,BOOT_RUN,1,0,0).status && s.run_slot==1);
  boot_core_handle(&s,&info,&r);assert((boot_get_u32(r.payload+32)&4U)!=0);
}
static void test_run_requires_its_own_physical_tc(void)
{
  boot_core_t s;init(&s);uint8_t a[64];make_image(a,sizeof(a),1);
  start(&s,1,a,sizeof(a));send_image(&s,1,a,sizeof(a));assert(!request(&s,BOOT_COMMIT,1,0,0).status);
  boot_packet_t run={.opcode=BOOT_RUN,.slot=1,.session=s.session,.sequence=s.next_sequence},ack;
  boot_core_handle(&s,&run,&ack);assert(!ack.status && s.run_slot==1);
  assert(!boot_run_after_tc(&s,&run,&ack,0));
  boot_packet_t info={.opcode=BOOT_INFO},response;boot_core_handle(&s,&info,&response);
  assert(!boot_run_after_tc(&s,&info,&response,1));
  boot_core_handle(&s,&run,&ack);assert(!ack.status && boot_run_after_tc(&s,&run,&ack,1)==1);
  boot_packet_t wrong=ack;wrong.sequence++;assert(!boot_run_after_tc(&s,&run,&wrong,1));
  wrong=ack;wrong.session++;assert(!boot_run_after_tc(&s,&run,&wrong,1));
  wrong=ack;wrong.slot=2;assert(!boot_run_after_tc(&s,&run,&wrong,1));
  boot_packet_t abort={.opcode=BOOT_ABORT,.session=s.session,.sequence=s.next_sequence};
  boot_core_handle(&s,&abort,&response);assert(!response.status && !s.run_slot);
  assert(!boot_run_after_tc(&s,&run,&ack,1));
  boot_core_handle(&s,&run,&response);assert(response.status==BOOT_ERR_SEQUENCE);
  assert(!boot_run_after_tc(&s,&run,&response,1));
}
int main(void)
{
  test_valid_slots_and_default();test_idempotence_and_gate();test_power_cut_and_crc();test_limits_vectors_and_parser();test_new_client_info_abort_and_recovery();test_run_requires_its_own_physical_tc();
  puts("Bootloader slot/transaction/power-cut/parser regressions passed");return 0;
}
