/* Offline PTY peer: links the production boot parser and state machine.
 * Flash is an in-memory STM32H743 two-bank model. No peripheral access. */
#include "boot_core.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static uint8_t storage[0x200000];
static unsigned erases[3],programs[3],commands[7];
static unsigned crc_rejects;
static uint8_t executed_slot;
static uint8_t failed_once;
static const char *report_path,*failure;
static uint32_t a_before;
static unsigned address_slot(uint32_t address)
{return address>=BOOT_A_ORIGIN && address<BOOT_B_ORIGIN?1U:
  address>=BOOT_B_ORIGIN && address<BOOT_FLASH_END?2U:0U;}
static int flash_read(uint32_t address,void *out,size_t n,void *user)
{
  (void)user;
  if(address<BOOT_FLASH_BASE || address>BOOT_FLASH_END || n>BOOT_FLASH_END-address)return 0;
  memcpy(out,storage+address-BOOT_FLASH_BASE,n);return 1;
}
static int flash_erase(uint32_t address,void *user)
{
  (void)user;unsigned slot=address_slot(address);
  if(!slot || (address&(BOOT_SECTOR_BYTES-1U)))return 0;
  if(failure && !strcmp(failure,"erase"))return 0;
  memset(storage+address-BOOT_FLASH_BASE,0xff,BOOT_SECTOR_BYTES);erases[slot]++;return 1;
}
static int flash_program(uint32_t address,const uint8_t word[32],void *user)
{
  (void)user;unsigned slot=address_slot(address);
  if(!slot || (address&31U) || address>BOOT_FLASH_END-32U)return 0;
  if(failure && !strcmp(failure,"program"))return 0;
  uint8_t *p=storage+address-BOOT_FLASH_BASE;
  /* Never program a flashword twice: H7 ECC ownership is stricter than just
   * checking whether all requested transitions change1 to0. */
  for(unsigned i=0;i<32;i++)if(p[i]!=0xff)return 0;
  memcpy(p,word,32);programs[slot]++;return 1;
}
static void seed_a(void)
{
  uint8_t *p=storage+BOOT_A_ORIGIN-BOOT_FLASH_BASE;
  memset(p,0x5a,64);boot_put_u32(p,0x24080000);boot_put_u32(p+4,BOOT_A_ORIGIN+9U);
  uint8_t *m=storage+BOOT_A_ORIGIN+BOOT_A_BYTES-32U-BOOT_FLASH_BASE;
  boot_put_u32(m,BOOT_MANIFEST_MAGIC);boot_put_u32(m+4,BOOT_LAYOUT_VERSION);
  boot_put_u32(m+8,1);boot_put_u32(m+12,BOOT_A_ORIGIN);boot_put_u32(m+16,64);
  boot_put_u32(m+20,boot_crc32c(p,64));boot_put_u32(m+24,~UINT32_C(64));
  boot_put_u32(m+28,boot_crc32c(m,28));
  a_before=boot_crc32c(p,BOOT_A_BYTES);
}
static void report(const boot_core_t *core)
{
  if(!report_path)return;
  char temporary[1024];int written=snprintf(temporary,sizeof(temporary),"%s.tmp",report_path);
  if(written<0 || (size_t)written>=sizeof(temporary))return;
  FILE *out=fopen(temporary,"w");if(!out)return;
  fprintf(out,"{\"a_before\":%u,\"a_after\":%u,\"a_valid\":%d,\"b_valid\":%d,"
    "\"erase_a\":%u,\"erase_b\":%u,\"program_a\":%u,\"program_b\":%u,"
    "\"begin\":%u,\"data\":%u,\"commit\":%u,\"run_slot\":%u,\"faulted\":%u,\"crc_rejects\":%u,"
    "\"abort\":%u,\"next_sequence\":%u,\"receiving\":%u,\"selected\":%u,\"offset\":%u,\"executed_slot\":%u}\n",
    a_before,boot_crc32c(storage+BOOT_A_ORIGIN-BOOT_FLASH_BASE,BOOT_A_BYTES),
    boot_image_valid(&core->flash,1),boot_image_valid(&core->flash,2),
    erases[1],erases[2],programs[1],programs[2],commands[BOOT_BEGIN],commands[BOOT_DATA],
    commands[BOOT_COMMIT],core->run_slot,core->faulted,crc_rejects,
    commands[BOOT_ABORT],core->next_sequence,core->receiving,core->selected,core->offset,executed_slot);
  if(!fclose(out))(void)rename(temporary,report_path);
}
int main(int argc,char **argv)
{
  if(argc<2 || argc>3)return 2;
  report_path=argv[1];failure=argc==3?argv[2]:NULL;
  memset(storage,0xff,sizeof(storage));seed_a();
  if(failure && !strcmp(failure,"a-invalid")) {
    storage[BOOT_A_ORIGIN+BOOT_A_BYTES-32U-BOOT_FLASH_BASE]=0;
    a_before=boot_crc32c(storage+BOOT_A_ORIGIN-BOOT_FLASH_BASE,BOOT_A_BYTES);
  }
  const boot_flash_ops_t flash={flash_read,flash_erase,flash_program,NULL};
  boot_core_t core;boot_core_init(&core,&flash,0x6b123456);
  boot_parser_t parser={0};boot_packet_t request,response;uint8_t input[64],wire[BOOT_MAX_FRAME];
  report(&core);
  for(;;) {
    ssize_t n=read(STDIN_FILENO,input,sizeof(input));
    if(n<0 && errno==EINTR)continue;
    if(n<=0)break;
    for(ssize_t i=0;i<n;i++) {
      int parsed=boot_parser_feed(&parser,input[i],&request);
      if(parsed<0) {
        crc_rejects++;memset(&response,0,sizeof(response));response.opcode=BOOT_RETRY;
        response.status=BOOT_ERR_CRC;response.slot=core.selected;response.sequence=core.next_sequence;
        response.session=core.session;response.length=8;
        boot_put_u32(response.payload,core.next_sequence);boot_put_u32(response.payload+4,core.offset);
        report(&core);
      } else if(parsed>0) {
      if(request.opcode<7U)commands[request.opcode]++;
      if(failure && !strcmp(failure,"silent-info") && request.opcode==BOOT_INFO) {report(&core);continue;}
      if(failure && !strcmp(failure,"readback") && request.opcode==BOOT_COMMIT)
        storage[boot_slot_origin(request.slot)-BOOT_FLASH_BASE+16U]^=1U;
      boot_core_handle(&core,&request,&response);report(&core);
      if(failure && (!strcmp(failure,"boot-fail") || !strcmp(failure,"a-invalid")) && request.opcode==BOOT_INFO) {
        boot_packet_t failure_frame;memset(&failure_frame,0,sizeof(failure_frame));
        failure_frame.opcode=BOOT_START_FAILED;failure_frame.slot=1;failure_frame.status=BOOT_ERR_IMAGE;
        size_t count=boot_packet_encode(wire,sizeof(wire),&failure_frame);
        if(write(STDOUT_FILENO,wire,count)!=(ssize_t)count)return 5;
      }
      if(failure && !strcmp(failure,"timeout") && request.opcode==BOOT_DATA)continue;
      if(failure && !failed_once && ((!strcmp(failure,"drop-once") && request.opcode==BOOT_DATA) ||
          (!strcmp(failure,"begin-drop-once") && request.opcode==BOOT_BEGIN) ||
          (!strcmp(failure,"commit-drop-once") && request.opcode==BOOT_COMMIT) ||
          (!strcmp(failure,"abort-drop-once") && request.opcode==BOOT_ABORT))) {failed_once=1;continue;}
      } else continue;
      size_t length=boot_packet_encode(wire,sizeof(wire),&response);
      if(failure && request.opcode==BOOT_DATA &&
          (!strcmp(failure,"crc") || (!strcmp(failure,"crc-once") && !failed_once))) {
        failed_once=1;wire[length-1U]^=1U;
      }
      size_t sent=0;
      while(sent<length) {
        ssize_t written=write(STDOUT_FILENO,wire+sent,length-sent);
        if(written<0 && errno==EINTR)continue;
        if(written<=0)return 3;
        sent+=(size_t)written;
      }
      if(parsed>0) {
        uint8_t tx_ok=!(failure && !strcmp(failure,"run-tc-fail") && request.opcode==BOOT_RUN);
        uint8_t run=boot_run_after_tc(&core,&request,&response,tx_ok);
        if(run) {executed_slot=run;report(&core);}
      }
      if(failure && !strcmp(failure,"duplicate") && parsed>0 && request.opcode==BOOT_DATA)
        if(write(STDOUT_FILENO,wire,length)!=(ssize_t)length)return 4;
    }
  }
  return 0;
}
