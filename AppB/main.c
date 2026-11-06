/* Minimal temporary payload. Keep this sole USART1 reader and its boot-entry
 * service when adding a peripheral experiment; see AppB/AGENTS.md. */
#include "stm32h743xx.h"
#include "boot_nonce.h"
#include "app_boot_enter.h"
#include "service_budget.h"
#include "../Bootloader/boot_request.h"
#include "../Bootloader/boot_cycle_clock.h"
#include <string.h>

static app_boot_enter_t boot_enter;
static wire_v3_stream_t rx;
static uint8_t boot[16],boot_valid,tx[160];
static size_t tx_size,tx_at;
static uint32_t ticks,last_cycles,hello_sequence,hello_due,tx_started;
static uint8_t tx_kind;
app_b_service_budget_t app_b_maintenance_diagnostics;
uint32_t HAL_GetTick(void)
{
  uint32_t cycles=DWT->CYCCNT,elapsed=(cycles-last_cycles)/64000U;
  ticks+=elapsed;last_cycles+=elapsed*64000U;return ticks;
}
/* Experiments override this weak hook. Each invocation must be bounded and
 * return promptly even when a peripheral is absent or has stopped replying. */
__attribute__((weak)) void app_b_task_service(uint32_t now_ms){(void)now_ms;}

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
  USART1->CR1=USART_CR1_FIFOEN|USART_CR1_TE|USART_CR1_RE|USART_CR1_UE;
}
static int send_frame(const wire_v3_header_t *h,const uint8_t *bytes,size_t n,void *unused)
{
  (void)unused;if(tx_size)return 0;
  tx_size=wire_v3_encode(tx,sizeof(tx),h,bytes,n);tx_at=0;
  if(!tx_size)return 0;
  tx_kind=h->kind;tx_started=HAL_GetTick();return 1;
}
static void tx_service(uint32_t now)
{
  if(!tx_size)return;
  if((uint32_t)(now-tx_started)>=200U) {tx_size=tx_at=0;return;}
  if(tx_at<tx_size && (USART1->ISR&USART_ISR_TXE_TXFNF))USART1->TDR=tx[tx_at++];
  if(tx_at==tx_size && (USART1->ISR&USART_ISR_TC)) {
    if(tx_kind==WIRE_KIND_BOOT_ENTER_ACK) {
      uint8_t raw[64];wire_v3_frame_t f;
      if(wire_v3_decode(tx,tx_size-1U,raw,sizeof(raw),&f))app_boot_enter_completed(&boot_enter,&f,1,now);
    }
    tx_size=tx_at=0;
  }
}
static void hello(uint32_t now)
{
  if(tx_size || (int32_t)(now-hello_due)<0)return;
  hello_due=now+1000U;
  wire_payload_hello_t p={.boot_valid=boot_valid,.build="app-b-temporary",
    .uart_baud=1000000U,.tick_hz=1000000U,
    .init_status=(app_b_maintenance_diagnostics.rx_errors?1U:0U)|
      (app_b_maintenance_diagnostics.rx_gap_exceeded?2U:0U)|
      (app_b_maintenance_diagnostics.task_suspended?4U:0U)};
  uint32_t uid[3]={*(volatile uint32_t *)UID_BASE,*(volatile uint32_t *)(UID_BASE+4U),*(volatile uint32_t *)(UID_BASE+8U)};
  for(unsigned i=0;i<3;i++)wire_v3_write_u32(p.device_uid+4U*i,uid[i]);
  wire_v3_header_t h={.kind=WIRE_KIND_HELLO,.attempt_sequence=hello_sequence++,.clock_us=(uint64_t)now*1000U};
  memcpy(h.boot_id,boot,16);
  uint8_t bytes[WIRE_PAYLOAD_HELLO_BYTES];size_t n=wire_schema_encode_hello(bytes,sizeof(bytes),&p);
  if(n)(void)send_frame(&h,bytes,n,0);
}
int main(void)
{
  if(!boot_cycle_clock_start())boot_request_reset();
  uart_init();boot_valid=boot_nonce_generate(boot);
  if(!app_boot_enter_boot_ready(boot,boot_valid))boot_request_reset();
  wire_v3_stream_init(&rx);app_boot_enter_init(&boot_enter);
  uint32_t previous_rx_cycles=DWT->CYCCNT;
  for(;;) {
    IWDG1->KR=0xaaaa;uint32_t now=HAL_GetTick();
    uint32_t rx_cycles=DWT->CYCCNT;
    uint8_t gap=app_b_rx_gap(&app_b_maintenance_diagnostics,rx_cycles-previous_rx_cycles);
    previous_rx_cycles=rx_cycles;
    if(gap || (USART1->ISR&(USART_ISR_ORE|USART_ISR_NE|USART_ISR_FE|USART_ISR_PE))) {
      if(USART1->ISR&(USART_ISR_ORE|USART_ISR_NE|USART_ISR_FE|USART_ISR_PE))app_b_maintenance_diagnostics.rx_errors++;
      USART1->ICR=USART_ICR_ORECF|USART_ICR_NECF|USART_ICR_FECF|USART_ICR_PECF;
      USART1->RQR=USART_RQR_RXFRQ;
      wire_v3_stream_init(&rx);
    }
    for(unsigned i=0;i<32U && (USART1->ISR&USART_ISR_RXNE_RXFNE);i++) {
      uint8_t byte=(uint8_t)USART1->RDR;wire_v3_frame_t f;
      if(wire_v3_stream_feed_bounded(&rx,byte,126U,&f))
        (void)app_boot_enter_consume(&boot_enter,&f,boot,boot_valid,now);
    }
    tx_service(now);app_boot_enter_service(&boot_enter,now,send_frame,0);
    if(app_boot_enter_take_reset(&boot_enter))boot_request_reset();
    hello(now);
    if(!app_b_maintenance_diagnostics.task_suspended) {
      uint32_t began=DWT->CYCCNT;app_b_task_service(now);
      app_b_task_elapsed(&app_b_maintenance_diagnostics,DWT->CYCCNT-began);
    }
  }
}
