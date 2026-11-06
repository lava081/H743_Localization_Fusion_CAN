/* H743 2MiB, unswapped flash, software-started watchdog option.
 * UART1 PA9/10 AF7, HSI64MHz, 1Mbaud8N1, no DMA/interrupts/application I/O.
 * Flash busy loops execute from AXI SRAM, with DWT deadlines and IWDG feed.
 * Host uses stop-and-wait; no receive traffic is permitted before response. */
#include "stm32h743xx.h"
#include "boot_core.h"
#include "boot_request.h"
#include "boot_nonce.h"
#include "boot_cycle_clock.h"
#include <string.h>
#define RAM_CODE __attribute__((section(".RamFunc"),noinline))
#define FLASH_ERRORS (FLASH_SR_WRPERR|FLASH_SR_PGSERR|FLASH_SR_STRBERR|FLASH_SR_INCERR|FLASH_SR_OPERR|FLASH_SR_RDPERR|FLASH_SR_RDSERR|FLASH_SR_SNECCERR|FLASH_SR_DBECCERR|FLASH_SR_CRCRDERR)
#define CYCLES_MS UINT32_C(64000)
static boot_core_t core;
static boot_parser_t parser;
static uint8_t tx[BOOT_MAX_FRAME],event_tx[24];
static uint8_t event_length,event_offset;
static void event_service(void)
{
  if(!event_length)return;
  if(event_offset<event_length && (USART1->ISR&USART_ISR_TXE_TXFNF))USART1->TDR=event_tx[event_offset++];
  if(event_offset==event_length && (USART1->ISR&USART_ISR_TC))event_length=event_offset=0;
}
static int finish_event(void)
{
  uint32_t start=DWT->CYCCNT;
  while(event_length) {
    event_service();IWDG1->KR=0xaaaa;
    if((uint32_t)(DWT->CYCCNT-start)>UINT32_C(6400000))return 0;
  }
  return 1;
}
static volatile uint8_t flash_stuck;
volatile uint32_t boot_cycle_clock_fault;
static volatile uint8_t probe_active,probe_failed;
static volatile uint32_t probe_address;
/* Read-only SWD diagnostics for a rejected application Flash ECC read. */
volatile uint32_t boot_flash_read_faults,boot_flash_fault_sr1,boot_flash_fault_sr2;
volatile uint32_t boot_flash_fault_ecc1,boot_flash_fault_ecc2,boot_flash_fault_cfsr;
extern uint8_t boot_probe_load,boot_probe_resume;
__attribute__((naked,noinline)) static uint32_t probe_word(uint32_t address)
{
  (void)address;
  __asm volatile(".global boot_probe_load\nboot_probe_load:\nldr r0,[r0]\n"
                 ".global boot_probe_resume\nboot_probe_resume:\nbx lr\n");
}
/* RM0433 double-ECC reads report AXI BusFault. Recovery applies only to the
 * single known data-load instruction, never arbitrary application execution.
 * ES0392: BFAR may be incorrect; use ECC_FA registers for diagnostic address. */
void boot_fault_handler(uint32_t *stack,uint32_t exc_return)
{
  if(!(exc_return&(1U<<4)))stack+=18;
  uint32_t pc=stack[6]&~1U,sr1=FLASH->SR1,sr2=FLASH->SR2,cfsr=SCB->CFSR;
  uint32_t relevant=SCB_CFSR_PRECISERR_Msk|SCB_CFSR_BFARVALID_Msk;
  uint32_t bank_error=probe_address<0x08100000U?sr1:sr2;
  if(probe_active && probe_address>=BOOT_A_ORIGIN && probe_address<BOOT_FLASH_END &&
      (bank_error&FLASH_SR_DBECCERR) && (cfsr&SCB_CFSR_PRECISERR_Msk) &&
      !(cfsr&~relevant) && pc==(uint32_t)&boot_probe_load) {
    boot_flash_read_faults++;boot_flash_fault_sr1=sr1;boot_flash_fault_sr2=sr2;
    boot_flash_fault_ecc1=FLASH->ECC_FA1;boot_flash_fault_ecc2=FLASH->ECC_FA2;
    boot_flash_fault_cfsr=cfsr;
    if(probe_address<0x08100000U)FLASH->CCR1=FLASH_SR_DBECCERR|FLASH_SR_SNECCERR;
    else FLASH->CCR2=FLASH_SR_DBECCERR|FLASH_SR_SNECCERR;
    SCB->CFSR=cfsr&relevant;SCB->HFSR=SCB_HFSR_FORCED_Msk;
    probe_failed=1;stack[0]=0;stack[6]=(uint32_t)&boot_probe_resume;
    __DSB();__ISB();return;
  }
  for(;;){}
}
static uint32_t ticks_ms,last_cycles;
static uint32_t now_ms(void)
{
  uint32_t cycles=DWT->CYCCNT;
  uint32_t elapsed=(cycles-last_cycles)/CYCLES_MS;
  ticks_ms+=elapsed;last_cycles+=elapsed*CYCLES_MS;return ticks_ms;
}
uint32_t HAL_GetTick(void){return now_ms();}
static void feed(void){IWDG1->KR=0xaaaa;}
static void uart_init(void)
{
  RCC->AHB4ENR|=RCC_AHB4ENR_GPIOAEN;RCC->APB2ENR|=RCC_APB2ENR_USART1EN;
  (void)RCC->APB2ENR;
  GPIOA->MODER=(GPIOA->MODER&~((3U<<18)|(3U<<20)))|(2U<<18)|(2U<<20);
  GPIOA->AFR[1]=(GPIOA->AFR[1]&~((15U<<4)|(15U<<8)))|(7U<<4)|(7U<<8);
  GPIOA->PUPDR=(GPIOA->PUPDR&~((3U<<18)|(3U<<20)))|(1U<<18)|(1U<<20);
  GPIOA->OSPEEDR|=(3U<<18)|(3U<<20);
  USART1->CR1=0;USART1->CR2=0;USART1->CR3=0;USART1->PRESC=0;
  USART1->BRR=64;USART1->ICR=UINT32_MAX;
  USART1->CR1=USART_CR1_TE|USART_CR1_RE|USART_CR1_UE;
}
static int transmit(const uint8_t *p,size_t length)
{
  uint32_t started=DWT->CYCCNT;
  for(size_t i=0;i<length;i++) {
    while(!(USART1->ISR&USART_ISR_TXE_TXFNF)) {
      feed();if((uint32_t)(DWT->CYCCNT-started)>CYCLES_MS*100U)return 0;
    }
    USART1->TDR=p[i];
  }
  while(!(USART1->ISR&USART_ISR_TC)) {
    feed();if((uint32_t)(DWT->CYCCNT-started)>CYCLES_MS*100U)return 0;
  }
  return 1;
}
static RAM_CODE int flash_operation(uint32_t address,const uint32_t *word,uint8_t erase)
{
  /* Whole call graph and literals remain in .RamFunc. No Flash reads, HAL,
   * SysTick, interrupts or library calls while the selected bank is busy. */
  volatile uint32_t *cr=address<0x08100000U?&FLASH->CR1:&FLASH->CR2;
  volatile uint32_t *sr=address<0x08100000U?&FLASH->SR1:&FLASH->SR2;
  volatile uint32_t *ccr=address<0x08100000U?&FLASH->CCR1:&FLASH->CCR2;
  volatile uint32_t *key=address<0x08100000U?&FLASH->KEYR1:&FLASH->KEYR2;
  uint32_t started=DWT->CYCCNT;
  if(*sr&(FLASH_SR_BSY|FLASH_SR_QW|FLASH_SR_WBNE))return 0;
  if(*cr&FLASH_CR_LOCK){*key=0x45670123U;*key=0xcdef89abU;}
  if(*cr&FLASH_CR_LOCK)return 0;
  *ccr=FLASH_ERRORS|FLASH_SR_EOP;
  if(erase) {
    uint32_t sector=(address&0x000fffffU)>>17;
    *cr=(*cr&~(FLASH_CR_PSIZE|FLASH_CR_SNB|FLASH_CR_PG|FLASH_CR_BER))|
      FLASH_CR_PSIZE_1|FLASH_CR_SER|(sector<<FLASH_CR_SNB_Pos);
    *cr|=FLASH_CR_START;
  } else {
    *cr=(*cr&~(FLASH_CR_SER|FLASH_CR_BER|FLASH_CR_SNB))|FLASH_CR_PG;
    __DSB();__ISB();
    volatile uint32_t *out=(volatile uint32_t *)(uintptr_t)address;
    for(unsigned i=0;i<8;i++)out[i]=word[i];
    __DSB();__ISB();
  }
  while(*sr&(FLASH_SR_BSY|FLASH_SR_QW|FLASH_SR_WBNE)) {
    IWDG1->KR=0xaaaa;
    if((uint32_t)(DWT->CYCCNT-started)>640000000U) {
      /* Never return into a still-busy same-bank Flash instruction fetch.
       * Terminal SRAM loop is observable through SWD; no reset/retry/write. */
      flash_stuck=1;
      for(;;){IWDG1->KR=0xaaaa;}
    }
  }
  int ok=(*sr&FLASH_ERRORS)==0;
  *ccr=FLASH_ERRORS|FLASH_SR_EOP;
  *cr=(*cr&~(FLASH_CR_PG|FLASH_CR_SER|FLASH_CR_SNB))|FLASH_CR_LOCK;
  __DSB();__ISB();return ok;
}
static int readable(uint32_t address,size_t length)
{return address>=BOOT_A_ORIGIN && address<=BOOT_FLASH_END && length<=BOOT_FLASH_END-address;}
static int read_flash(uint32_t address,void *out,size_t length,void *user)
{
  (void)user;if(!readable(address,length))return 0;
  if(address&3U)return 0;
  uint8_t *p=out;
  for(size_t i=0;i<length;i+=4U) {
    probe_failed=0;probe_address=address+(uint32_t)i;probe_active=1;__DSB();
    uint32_t value=probe_word(probe_address);
    __DSB();probe_active=0;
    if(probe_failed)return 0;
    size_t part=length-i<4U?length-i:4U;
    for(size_t j=0;j<part;j++)p[i+j]=(uint8_t)(value>>(8U*j));
  }
  feed();return 1;
}
static int erase_sector(uint32_t address,void *user)
{
  (void)user;
  if(address<BOOT_A_ORIGIN || address>=BOOT_FLASH_END || address&(BOOT_SECTOR_BYTES-1U))return 0;
  return flash_operation(address,0,1);
}
static int program_word(uint32_t address,const uint8_t bytes[32],void *user)
{
  (void)user;
  if(!readable(address,32) || (address&31U))return 0;
  uint32_t aligned[8];memcpy(aligned,bytes,32);
  return flash_operation(address,aligned,0);
}
__attribute__((naked,noreturn)) static void branch_application(uint32_t msp,uint32_t pc)
{
  (void)msp;(void)pc;
  __asm volatile("msr msp,r0\n"
                 "movs r2,#0\n"
                 "msr control,r2\n"
                 "msr basepri,r2\n"
                 "msr faultmask,r2\n"
                 "dsb\n"
                 "isb\n"
                 "cpsie i\n"
                 "bx r1\n");
}
static void jump(uint8_t slot)
{
  uint32_t origin=boot_slot_origin(slot);
  if(!boot_image_valid(&core.flash,slot))return;
  __disable_irq();USART1->CR1=0;
  SysTick->CTRL=0;SysTick->LOAD=0;SysTick->VAL=0;
  for(unsigned i=0;i<8;i++){NVIC->ICER[i]=UINT32_MAX;NVIC->ICPR[i]=UINT32_MAX;}
  SCB->ICSR=SCB_ICSR_PENDSTCLR_Msk|SCB_ICSR_PENDSVCLR_Msk;
  if(SCB->CCR&SCB_CCR_DC_Msk)SCB_DisableDCache();
  if(SCB->CCR&SCB_CCR_IC_Msk)SCB_DisableICache();
  SCB->VTOR=origin;__DSB();__ISB();
  branch_application(*(volatile uint32_t *)(uintptr_t)origin,*(volatile uint32_t *)(uintptr_t)(origin+4U));
}
int main(void)
{
  __disable_irq();uint8_t cycle_ready=boot_cycle_clock_start();
  uint8_t requested=boot_request_consume();
  boot_flash_ops_t ops={read_flash,erase_sector,program_word,0};
  uint8_t layout_supported=(*(volatile uint16_t *)FLASHSIZE_BASE==2048U) &&
    !(FLASH->OPTSR_CUR&FLASH_OPTSR_SWAP_BANK_OPT);
  boot_request_record_diagnostic(cycle_ready?0U:1U);
  if(!cycle_ready) {
    boot_cycle_clock_fault=1;
    /* CRC/vector verification is bounded by image size and needs no DWT.
     * Keep a healthy default A usable, but never start maintenance writes
     * or pretend to provide timed serial windows without a real clock. */
    boot_core_init(&core,&ops,1U);
    if(layout_supported && boot_image_valid(&ops,1))jump(1);
    for(;;)feed();
  }
  uint8_t nonce[16];uint8_t nonce_valid=boot_nonce_generate(nonce);
  uint32_t session=nonce_valid?boot_get_u32(nonce):0;
  boot_core_init(&core,&ops,session);
  /* Hardware layout mismatch refuses all writes instead of silently mapping
   * a swapped/smaller device onto this physical erase contract. */
  uint8_t writable_session=layout_supported && nonce_valid && session;
  uart_init();uint32_t entered=now_ms(),last_activity=entered;
  uint32_t last_retry=entered-50U,last_failure=entered;
  uint8_t default_checked=0,default_valid=0,start_failure=0;
  for(;;) {
    feed();event_service();uint32_t now=now_ms();
    uint32_t errors=USART1->ISR&(USART_ISR_ORE|USART_ISR_NE|USART_ISR_FE|USART_ISR_PE);
    if(errors){USART1->ICR=errors;memset(&parser,0,sizeof(parser));}
    if(USART1->ISR&USART_ISR_RXNE_RXFNE) {
      uint8_t byte=(uint8_t)USART1->RDR;boot_packet_t q,r;
      int parsed=boot_parser_feed(&parser,byte,&q);
      if(parsed<0 && writable_session && (uint32_t)(now-last_retry)>=50U) {
        memset(&r,0,sizeof(r));r.opcode=BOOT_RETRY;r.slot=core.selected;
        r.status=BOOT_ERR_CRC;r.sequence=core.next_sequence;r.session=core.session;r.length=8;
        boot_put_u32(r.payload,core.next_sequence);boot_put_u32(r.payload+4,core.offset);
        size_t n=boot_packet_encode(tx,sizeof(tx),&r);
        if(finish_event())(void)transmit(tx,n);
        last_retry=now_ms();
      } else if(parsed>0) {
        if(!writable_session && q.opcode!=BOOT_INFO) {
          memset(&r,0,sizeof(r));r.opcode=q.opcode|0x80;r.slot=q.slot;r.sequence=q.sequence;
          r.session=core.session;r.status=BOOT_ERR_FLASH;
        } else boot_core_handle(&core,&q,&r);
        if(!r.status && (q.opcode==BOOT_BEGIN || q.opcode==BOOT_COMMIT || q.opcode==BOOT_ABORT)) {
          /* A previously-invalid default may have just been recommitted. */
          default_checked=default_valid=start_failure=0;
        }
        last_activity=now_ms();size_t n=boot_packet_encode(tx,sizeof(tx),&r);
        if(n && finish_event()) {
          uint8_t run=boot_run_after_tc(&core,&q,&r,(uint8_t)transmit(tx,n));
          if(run)jump(run);
        }
      }
    }
    /* INFO claims30s to prepare BEGIN. A transfer/error never auto-runs an
     * application. No task on ordinary boot defaults to valid A after1.5s. */
    now=now_ms();
    if(boot_default_due(&core,requested,entered,last_activity,now)) {
      if(!default_checked) {
        default_valid=layout_supported && boot_image_valid(&core.flash,1);default_checked=1;
      }
      if(default_valid)jump(1);
      start_failure=1;entered=last_activity=now;requested=0;boot_default_rejected(&core);
    }
    if(start_failure && !core.claimed && !core.selected && !event_length && (uint32_t)(now-last_failure)>=1000U) {
      boot_packet_t event={.opcode=BOOT_START_FAILED,.slot=1,.status=BOOT_ERR_IMAGE};
      event_length=(uint8_t)boot_packet_encode(event_tx,sizeof(event_tx),&event);
      event_offset=0;last_failure=now_ms();
    }
  }
}
void NMI_Handler(void){for(;;){}}
__attribute__((naked)) void HardFault_Handler(void)
{
  __asm volatile("tst lr,#4\nite eq\nmrseq r0,msp\nmrsne r0,psp\nmov r1,lr\nb boot_fault_handler\n");
}
