#define _GNU_SOURCE
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include "dma_abort_hal_boundary.h"
/* Anonymous userspace RAM at the peripheral virtual addresses. No /dev/mem,
 * hardware, device file or serial port is used by this production-C test. */
static UART_HandleTypeDef huart3;
static UART_HandleTypeDef other_uart;
static DMA_HandleTypeDef hdma_usart3_rx;
static unsigned irq_enabled,irq_pending,irq_active,irq_disable_calls,irq_enable_calls;
static unsigned error_callbacks,abort_callbacks,unknown_callbacks,irq_wins;
static unsigned natural_tc_before_disable,other_error_callbacks;
static uint32_t SystemCoreClock=400000000U;
uint32_t HAL_DMA_GetState(DMA_HandleTypeDef *d){return d->State;}
static void HAL_DMA_IRQHandler(DMA_HandleTypeDef *);
static uint32_t NVIC_GetEnableIRQ(int irq){assert(irq==DMA1_Stream1_IRQn);return irq_enabled;}
static uint32_t NVIC_GetActive(int irq){assert(irq==DMA1_Stream1_IRQn);return irq_active;}
static void NVIC_DisableIRQ(int irq)
{
  assert(irq==DMA1_Stream1_IRQn);irq_disable_calls++;
  if(irq_wins) {irq_wins=0;HAL_DMA_IRQHandler(&hdma_usart3_rx);}
  irq_enabled=0;
}
static void NVIC_EnableIRQ(int irq){assert(irq==DMA1_Stream1_IRQn);irq_enable_calls++;irq_enabled=1;}
static void __DSB(void){}
static void __ISB(void){}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u)
{
  assert(u->hdmarx->State==HAL_DMA_STATE_READY && u->hdmarx->Lock==HAL_UNLOCKED);
  if(u==&huart3)error_callbacks++;
  else {
    assert(u==&other_uart && u->gState==HAL_UART_STATE_BUSY_TX && u->TxXferCount==19);
    assert(!strcmp((const char *)u->pTxBuffPtr,"other UART independent TX"));other_error_callbacks++;
  }
}
void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *u)
{assert(u==&huart3);abort_callbacks++;}
static void unknown(DMA_HandleTypeDef *d){(void)d;unknown_callbacks++;}
#include "production_dma_abort.inc"
#include "production_uart_abort.inc"
#include "production_b_abort_poll.inc"
static void dma_disable_boundary(DMA_HandleTypeDef *d)
{
  if(natural_tc_before_disable) {
    natural_tc_before_disable=0;
    /* Exact production sequence: HAL sets State=ABORT, then is preempted
     * by natural circular TC while EN is still1, before its disable write. */
    assert(d->State==HAL_DMA_STATE_ABORT && (d->Instance->CR&DMA_SxCR_EN));
    DMA1->ISR=DMA_FLAG_TCIF0_4<<d->StreamIndex;HAL_DMA_IRQHandler(d);
    DMA1->ISR=0; /* Hardware W1C consumed that TC; abort emits no new TC. */
  }
  d->Instance->CR&=~DMA_SxCR_EN;
}
static void setup(void)
{
  memset((void *)(uintptr_t)0x40000000U,0,0x21000);
  memset(&huart3,0,sizeof(huart3));memset(&hdma_usart3_rx,0,sizeof(hdma_usart3_rx));
  irq_enabled=1;irq_pending=irq_active=irq_disable_calls=irq_enable_calls=0;
  error_callbacks=abort_callbacks=unknown_callbacks=irq_wins=0;
  natural_tc_before_disable=other_error_callbacks=0;
  huart3.Instance=USART3;huart3.hdmarx=&hdma_usart3_rx;
  huart3.gState=HAL_UART_STATE_READY;huart3.RxState=HAL_UART_STATE_BUSY_RX;
  huart3.ErrorCode=HAL_UART_ERROR_FE;
  hdma_usart3_rx.Instance=DMA1_Stream1;hdma_usart3_rx.Parent=&huart3;
  hdma_usart3_rx.StreamBaseAddress=(uintptr_t)DMA1;hdma_usart3_rx.StreamIndex=6;
  hdma_usart3_rx.State=HAL_DMA_STATE_BUSY;hdma_usart3_rx.Lock=HAL_LOCKED;
  hdma_usart3_rx.XferAbortCallback=UART_DMAAbortOnError;
  /* Exact live direct-byte P2M stream config, with EN initially set. */
  DMA1_Stream1->CR=0x12051fU;DMA1_Stream1->FCR=0x20U;DMA1_Stream1->NDTR=1024;
  UART_EndRxTransfer(&huart3);huart3.Instance->CR3&=~USART_CR3_DMAR;
  assert(HAL_DMA_Abort_IT(&hdma_usart3_rx)==HAL_OK);
  assert(hdma_usart3_rx.State==HAL_DMA_STATE_ABORT && !(DMA1_Stream1->CR&DMA_SxCR_EN));
  /* RAM model deliberately supplies no TC event when EN is cleared. */
  assert(DMA1->ISR==0 && hdma_usart3_rx.Lock==HAL_LOCKED);
}
static void assert_no_completion(void)
{assert(!error_callbacks && !abort_callbacks && !unknown_callbacks);}
int main(void)
{
  (void)UART_DMAReceiveCplt;(void)UART_DMARxHalfCplt;(void)UART_DMAError;
  void *memory=mmap((void *)(uintptr_t)0x40000000U,0x21000,PROT_READ|PROT_WRITE,
                   MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED_NOREPLACE,-1,0);
  assert(memory==(void *)(uintptr_t)0x40000000U);
  setup();HAL_DMA_IRQHandler(&hdma_usart3_rx);
  assert(hdma_usart3_rx.State==HAL_DMA_STATE_ABORT);assert_no_completion();
  irq_pending=1;Gnss_B_PollReceiveAbort();
  assert(error_callbacks==1 && !abort_callbacks && hdma_usart3_rx.State==HAL_DMA_STATE_READY);
  assert(hdma_usart3_rx.XferAbortCallback==UART_DMAAbortOnError);
  assert(irq_enabled==1 && irq_pending==1 && irq_disable_calls==1 && irq_enable_calls==1);
  assert(DMA1->IFCR==(0x3fU<<6));
  HAL_DMA_IRQHandler(&hdma_usart3_rx);Gnss_B_PollReceiveAbort();assert(error_callbacks==1);
  /* Disabled NVIC remains disabled and pending stays pending. */
  setup();irq_enabled=0;irq_pending=1;Gnss_B_PollReceiveAbort();
  assert(error_callbacks==1 && !irq_enabled && irq_pending && !irq_enable_calls);
  /* IRQ may win just before mask or poll may win while TC is pending. Both
   * call the same production helper, delivering the original callback once. */
  for(unsigned winner=0;winner<2;winner++) {
    setup();DMA1->ISR=DMA_FLAG_TCIF0_4<<6;irq_pending=1;irq_wins=winner;
    Gnss_B_PollReceiveAbort();HAL_DMA_IRQHandler(&hdma_usart3_rx);Gnss_B_PollReceiveAbort();
    assert(error_callbacks==1 && !abort_callbacks && irq_pending);
  }
  setup();DMA1_Stream1->CR|=DMA_SxCR_EN;DMA1->ISR=DMA_FLAG_TCIF0_4<<6;
  HAL_DMA_IRQHandler(&hdma_usart3_rx);assert_no_completion();
  assert(hdma_usart3_rx.State==HAL_DMA_STATE_ABORT && hdma_usart3_rx.Lock==HAL_LOCKED);
  DMA1_Stream1->CR&=~DMA_SxCR_EN;Gnss_B_PollReceiveAbort();assert(error_callbacks==1);
  /* Actual HAL Abort_IT natural-TC race: B defers until poll proves EN0.
   * A and IMU preserve their previous IRQ completion ordering and TX. */
  setup();hdma_usart3_rx.State=HAL_DMA_STATE_BUSY;DMA1_Stream1->CR|=DMA_SxCR_EN;
  natural_tc_before_disable=1;assert(HAL_DMA_Abort_IT(&hdma_usart3_rx)==HAL_OK);
  assert_no_completion();Gnss_B_PollReceiveAbort();assert(error_callbacks==1);
  for(unsigned receiver=0;receiver<2;receiver++) {
    setup();DMA_HandleTypeDef other=hdma_usart3_rx;other_uart=huart3;
    other.Instance=receiver?DMA1_Stream2:DMA1_Stream0;other.StreamIndex=receiver?16:0;
    other.State=HAL_DMA_STATE_BUSY;other.Parent=&other_uart;other_uart.hdmarx=&other;
    other_uart.Instance=(USART_TypeDef *)(uintptr_t)(receiver?0x40011400U:0x40004400U);
    other_uart.gState=HAL_UART_STATE_BUSY_TX;other_uart.TxXferCount=19;
    other_uart.pTxBuffPtr=(const uint8_t *)"other UART independent TX";
    other.Instance->CR=DMA_SxCR_EN|DMA_IT_TC|DMA_SxCR_CIRC;
    natural_tc_before_disable=1;assert(HAL_DMA_Abort_IT(&other)==HAL_OK);
    assert(other_error_callbacks==1 && other.State==HAL_DMA_STATE_READY && other.Lock==HAL_UNLOCKED);
    assert(!(other.Instance->CR&DMA_SxCR_EN));
    HAL_DMA_IRQHandler(&other);assert(other_error_callbacks==1);
  }
  /* Explicit UART receive abort's real callback remains its own callback. */
  setup();hdma_usart3_rx.State=HAL_DMA_STATE_BUSY;
  DMA1_Stream1->CR|=DMA_SxCR_EN;huart3.Instance->CR3|=USART_CR3_DMAR;
  huart3.RxState=HAL_UART_STATE_BUSY_RX;
  assert(HAL_UART_AbortReceive_IT(&huart3)==HAL_OK);
  assert(hdma_usart3_rx.XferAbortCallback==UART_DMARxOnlyAbortCallback);
  Gnss_B_PollReceiveAbort();assert(abort_callbacks==1 && !error_callbacks);
  for(unsigned bad=0;bad<16;bad++) {
    setup();
    switch(bad) {
      case 0:DMA1_Stream1->CR|=DMA_SxCR_EN;break;
      case 1:DMA1_Stream1->FCR|=DMA_SxFCR_DMDIS;break;
      case 2:DMA1_Stream1->CR|=DMA_SxCR_DIR;break;
      case 3:DMA1_Stream1->CR|=DMA_SxCR_PSIZE;break;
      case 4:DMA1_Stream1->CR|=DMA_SxCR_MSIZE;break;
      case 5:DMA1_Stream1->CR|=DMA_SxCR_PBURST;break;
      case 6:DMA1_Stream1->CR|=DMA_SxCR_DBM;break;
      case 7:DMA1_Stream1->CR|=DMA_SxCR_PFCTRL;break;
      case 8:hdma_usart3_rx.XferAbortCallback=unknown;break;
      case 9:hdma_usart3_rx.StreamIndex=0;break;
      case 10:hdma_usart3_rx.StreamBaseAddress+=4;break;
      case 11:huart3.Instance->CR3|=USART_CR3_DMAR;break;
      case 12:huart3.Instance->CR1|=USART_CR1_RXNEIE_RXFNEIE;break;
      case 13:DMA1->ISR=DMA_FLAG_TEIF0_4<<6;break;
      case 14:hdma_usart3_rx.ErrorCode=HAL_DMA_ERROR_TE;break;
      case 15:irq_active=1;break;
    }
    Gnss_B_PollReceiveAbort();assert_no_completion();
    assert(hdma_usart3_rx.State==HAL_DMA_STATE_ABORT && hdma_usart3_rx.Lock==HAL_LOCKED);
    assert(irq_enabled && !irq_pending);
  }
  setup();DMA_HandleTypeDef foreign=hdma_usart3_rx;huart3.hdmarx=&foreign;
  Gnss_B_PollReceiveAbort();assert_no_completion();assert(!irq_disable_calls);
  /* FS has no meaning with direct mode enabled; do not treat its value as
   * a FIFO completion witness or silently support a FIFO-enabled stream. */
  setup();DMA1_Stream1->FCR=0;Gnss_B_PollReceiveAbort();assert(error_callbacks==1);
  assert(munmap(memory,0x21000)==0);
  puts("Real DMA/UART abort chain: missingTC, sharedIRQ/poll, NVIC preservation and reject gates passed");
  return 0;
}
