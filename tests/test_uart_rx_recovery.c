#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "uart_rx_hal_boundary.h"
#include "uart_rx_recovery.h"
#include "gnss_b_uart_baud.h"
static gnss_b_uart_baud_t gnss_b_uart_baud;
static UART_HandleTypeDef huart1,huart2,huart3,huart6;
static USART_TypeDef uart_regs[3];
static DMA_Stream_TypeDef streams[3];
static DMA_HandleTypeDef dma[3];
static uart_rx_recovery_t sensor_rx_recovery[3];
enum { RX_ABORT_IDLE, RX_ABORT_DMA_WAIT, RX_ABORT_DMA_DONE, RX_ABORT_UART_WAIT };
static volatile uint8_t sensor_rx_abort_phase[3];
static unsigned uart1_rx_ready,uart1_rx_error,uart1_rx_aborting;
static unsigned uart_recovery_pending,tx_busy,tx_error,usart1_tx_error;
static uint32_t __get_PRIMASK(void){return 0;}
static void __disable_irq(void){}
static void __enable_irq(void){}
static unsigned stops,starts,discontinued[3],abort_calls;
static int abort_status,abort_sync,start_status,arm_error,abort_callback_on_error;
static int inject_b_error_abort;
static void UART_DMAAbortOnError(DMA_HandleTypeDef *);
static uint8_t buffers[3][1024];
static void dma_complete(DMA_HandleTypeDef *d)
{
  d->State=HAL_DMA_STATE_READY;d->Lock=HAL_UNLOCKED;d->Instance->CR&=~DMA_SxCR_EN;
  assert(d->XferAbortCallback);d->XferAbortCallback(d);
}
uint32_t HAL_DMA_GetState(DMA_HandleTypeDef *d)
{
  uint32_t before=d->State;
  if(inject_b_error_abort && d==&dma[2]) {
    /* Error IRQ after available() has read BUSY, before Sensor_Rx_Abort.
     * HAL owns the pending abort; its callback must not be replaced. */
    inject_b_error_abort=0;d->State=HAL_DMA_STATE_ABORT;
    d->XferAbortCallback=UART_DMAAbortOnError;
    huart3.Instance->CR3&=~USART_CR3_DMAR;huart3.RxState=HAL_UART_STATE_READY;
  }
  return before;
}
uint32_t HAL_DMA_GetError(DMA_HandleTypeDef *d){return d->ErrorCode;}
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *d){(void)d;stops++;return HAL_OK;}
HAL_StatusTypeDef HAL_DMA_Abort_IT(DMA_HandleTypeDef *d)
{
  abort_calls++;
  if(abort_status){
    if(abort_callback_on_error)dma_complete(d);
    return (HAL_StatusTypeDef)abort_status;
  }
  d->State=HAL_DMA_STATE_ABORT;
  if(abort_sync)dma_complete(d);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_DMA_Start_IT(DMA_HandleTypeDef *d,uint32_t src,uint32_t dst,uint32_t n)
{
  (void)src;(void)dst;starts++;
  if(start_status)return (HAL_StatusTypeDef)start_status;
  if(d->State!=HAL_DMA_STATE_READY || d->Lock!=HAL_UNLOCKED)return HAL_BUSY;
  d->State=HAL_DMA_STATE_BUSY;d->Lock=HAL_LOCKED;d->Instance->CR|=DMA_SxCR_EN;d->Instance->NDTR=n;
  return HAL_OK;
}
/* Exact HAL functions and exact application adapter are regenerated at build. */
#include "production_uart_rx.inc"
#include "production_rx_adapter.inc"
static void discontinue(void *ctx){discontinued[(uintptr_t)ctx]++;}
static int start(void *ctx)
{
  unsigned i=(unsigned)(uintptr_t)ctx;
  int status=HAL_UART_Receive_DMA(Sensor_UART(i),buffers[i],sizeof buffers[i]);
  if(arm_error)uart_rx_recovery_request(&sensor_rx_recovery[i],HAL_UART_ERROR_DMA);
  return status;
}
static void service(unsigned i,uint32_t now)
{
  Sensor_Rx_AbortPoll(i);
  uart_rx_recovery_t *s=&sensor_rx_recovery[i];
  uint8_t req=s->requested,done=s->completed;s->requested=s->completed=0;
  uart_rx_recovery_ops_t ops={discontinue,Sensor_Rx_Abort,Sensor_Rx_Ready,start,(void *)(uintptr_t)i};
  uart_rx_recovery_service(s,now,req,done,&ops);
}
static void init(void)
{
  memset(sensor_rx_recovery,0,sizeof sensor_rx_recovery);for(unsigned i=0;i<3;i++)sensor_rx_abort_phase[i]=0;
  memset(dma,0,sizeof dma);memset(streams,0,sizeof streams);memset(uart_regs,0,sizeof uart_regs);
  memset(discontinued,0,sizeof discontinued);abort_calls=starts=stops=0;abort_status=abort_sync=start_status=arm_error=abort_callback_on_error=0;
  inject_b_error_abort=0;gnss_b_uart_baud=(gnss_b_uart_baud_t){0};
  UART_HandleTypeDef *us[3]={&huart6,&huart2,&huart3};
  for(unsigned i=0;i<3;i++){
    memset(us[i],0,sizeof *us[i]);us[i]->Instance=&uart_regs[i];us[i]->hdmarx=&dma[i];
    us[i]->RxState=HAL_UART_STATE_READY;us[i]->gState=HAL_UART_STATE_BUSY_TX;
    us[i]->pTxBuffPtr=(const uint8_t *)"immutable config/RTCM";us[i]->TxXferCount=19;
    uart_regs[i].CR1=USART_CR1_TXEIE_TXFNFIE|USART_CR1_TCIE;
    uart_regs[i].CR3=USART_CR3_DMAR;dma[i].Instance=&streams[i];dma[i].Parent=us[i];
    us[i]->Init.BaudRate=115200;
    dma[i].State=HAL_DMA_STATE_BUSY;dma[i].Lock=HAL_LOCKED;streams[i].CR=DMA_SxCR_EN;
  }
}
static void tx_preserved(unsigned i)
{
  UART_HandleTypeDef *u=Sensor_UART(i);
  assert(u->gState==HAL_UART_STATE_BUSY_TX && u->TxXferCount==19);
  assert(!strcmp((const char *)u->pTxBuffPtr,"immutable config/RTCM"));
  assert((u->Instance->CR1&(USART_CR1_TXEIE_TXFNFIE|USART_CR1_TCIE))==(USART_CR1_TXEIE_TXFNFIE|USART_CR1_TCIE));
}
static void request(unsigned i){uart_rx_recovery_request(&sensor_rx_recovery[i],HAL_UART_ERROR_DMA);}
static int baud_quiet(void *p)
{(void)p;Sensor_Rx_AbortPoll(2);return sensor_rx_abort_phase[2]==RX_ABORT_IDLE && Sensor_Rx_Ready((void *)(uintptr_t)2);}
static void baud_disable(void *p){(void)p;}
static int baud_ack(void *p){(void)p;return 1;}
static int baud_config(uint32_t baud,void *p){(void)p;huart3.Init.BaudRate=baud;return 1;}
static int baud_start(void *p){(void)p;return start((void *)(uintptr_t)2)==HAL_OK;}
static gnss_b_uart_baud_ops_t baud_ops(void)
{return (gnss_b_uart_baud_ops_t){Gnss_B_Baud_Matches,Gnss_B_Baud_Available,Gnss_B_Baud_Abort,
  baud_quiet,baud_disable,baud_ack,baud_config,baud_ack,baud_start,0};}
static void test_baud_busy_race(void)
{
  init();huart3.gState=HAL_UART_STATE_READY;huart3.RxState=HAL_UART_STATE_BUSY_RX;
  gnss_b_uart_baud_ops_t o=baud_ops();
  inject_b_error_abort=1;
  assert(gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,100,&o)==0);
  assert(!gnss_b_uart_baud_blocked(&gnss_b_uart_baud) && gnss_b_uart_baud.pending);
  assert(dma[2].State==HAL_DMA_STATE_ABORT && dma[2].XferAbortCallback==UART_DMAAbortOnError);
  assert(!abort_calls && !starts && huart3.Init.BaudRate==115200);
  /* Complete the original HAL error abort and let normal B recovery run.
   * A still owns its independent TX throughout this B-only operation. */
  dma_complete(&dma[2]);assert(sensor_rx_recovery[2].requested);
  service(2,1);service(2,2);
  assert(sensor_rx_recovery[2].restarts==1 && starts==1);
  assert(!gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,6000,&o));
  assert(gnss_b_uart_baud_blocked(&gnss_b_uart_baud) && abort_calls==1);
  dma_complete(&dma[2]);
  assert(!gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,6001,&o));
  assert(!gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,6002,&o));
  assert(gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,6003,&o)==1);
  assert(huart3.Init.BaudRate==38400 && starts==2 && sensor_rx_recovery[2].restarts==1);
  tx_preserved(1);
  /* Known HAL-owned abort is filtered before callback or phase mutation. */
  init();huart3.gState=HAL_UART_STATE_READY;dma[2].State=HAL_DMA_STATE_ABORT;
  dma[2].XferAbortCallback=UART_DMAAbortOnError;
  assert(!Gnss_B_Baud_Available(0));
  assert(!gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,100,&o));
  assert(!gnss_b_uart_baud_blocked(&gnss_b_uart_baud) && !abort_calls);
  assert(dma[2].XferAbortCallback==UART_DMAAbortOnError);
  /* Genuine orphan-DMA ERROR remains a terminal failure, never READY. */
  init();huart3.gState=HAL_UART_STATE_READY;huart3.Instance->CR3=0;abort_status=HAL_ERROR;
  assert(gnss_b_uart_baud_change(&gnss_b_uart_baud,38400,100,&o)==-1);
  assert(gnss_b_uart_baud.reason==GNSS_B_BAUD_ABORT && gnss_b_uart_baud_blocked(&gnss_b_uart_baud));
  assert(huart3.Init.BaudRate==115200 && !starts);
}
int main(void)
{
  /* Reproduce exact deployed READY+BUSY failure with the real old HAL API. */
  init();assert(HAL_UART_DMAStop(&huart2)==HAL_OK);assert(stops==0);
  assert(HAL_UART_Receive_DMA(&huart2,buffers[1],1024)==HAL_ERROR);assert(dma[1].Lock==HAL_LOCKED);
  for(unsigned i=0;i<3;i++){
    init();request(i);service(i,0);assert(abort_calls==1 && starts==0);
    service(i,100);service(i,200);assert(abort_calls==1 && sensor_rx_recovery[i].abort_timeouts==1);
    dma_complete(&dma[i]);service(i,201);
    assert(sensor_rx_recovery[i].restarts==1 && discontinued[i]==1 && starts==1);
    tx_preserved(i);
    for(unsigned j=0;j<3;j++)if(i!=j)assert(!discontinued[j] && !sensor_rx_recovery[j].episodes);
    HAL_UART_AbortReceiveCpltCallback(Sensor_UART(i));service(i,202);
    assert(starts==1 && sensor_rx_recovery[i].unexpected_callbacks==1);
  }
  /* Orphan DMAR=0 requires a real DMA callback before UART abort/arm. */
  init();huart2.Instance->CR3=0;request(1);service(1,0);
  assert(sensor_rx_abort_phase[1]==RX_ABORT_DMA_WAIT);service(1,1000);assert(starts==0 && abort_calls==1);
  void (*late)(DMA_HandleTypeDef *)=dma[1].XferAbortCallback;
  late(&dma[1]);service(1,1001);assert(starts==0); /* callback without quiescence */
  dma_complete(&dma[1]);service(1,1002);assert(starts==1 && sensor_rx_recovery[1].restarts==1);
  late(&dma[1]);service(1,1003);assert(starts==1);tx_preserved(1);
  /* Synchronous HAL completion is published, never lost within abort call. */
  init();abort_sync=1;request(1);service(1,0);assert(starts==0);service(1,1);assert(starts==1);
  init();abort_sync=1;huart2.Instance->CR3=0;request(1);service(1,0);service(1,1);assert(starts==1);
  /* HAL_BUSY/ERROR do not manufacture quiescence or hot-loop the abort. */
  for(int status=HAL_ERROR;status<=HAL_BUSY;status++){
    init();huart2.Instance->CR3=0;abort_status=status;request(1);service(1,0);
    for(unsigned t=1;t<100;t++)service(1,t);
    assert(abort_calls==1 && discontinued[1]==1 && starts==0);
    abort_status=0;abort_sync=1;service(1,100);service(1,101);assert(starts==1);
    init();abort_status=status;request(1);service(1,0);service(1,1);
    assert(starts==0 && sensor_rx_recovery[1].unsafe_completions==1);
    abort_status=0;abort_sync=1;service(1,101);service(1,102);assert(starts==1);
  }
  /* Even a failing DMA return may have already delivered its real callback. */
  init();huart2.Instance->CR3=0;abort_status=HAL_ERROR;abort_callback_on_error=1;
  request(1);service(1,0);service(1,1);assert(starts==1 && sensor_rx_recovery[1].restarts==1);
  init();abort_status=HAL_ERROR;abort_callback_on_error=1;request(1);service(1,0);service(1,1);
  assert(starts==1 && sensor_rx_recovery[1].unexpected_callbacks==1);
  /* A second error captured with completion cannot disappear at rearm. */
  init();request(1);service(1,0);dma_complete(&dma[1]);request(1);service(1,1);
  assert(!starts && discontinued[1]==1);service(1,100);assert(!starts);
  service(1,101);service(1,102);assert(starts==1);
  /* Failed arm retries retain the source episode and 100 ms cadence. */
  init();abort_sync=1;request(1);service(1,0);start_status=HAL_BUSY;service(1,1);
  assert(sensor_rx_recovery[1].arm_failures==1);start_status=0;
  service(1,100);assert(starts==1);service(1,101);service(1,102);assert(starts==2 && discontinued[1]==1);
  /* Preserve the HAL error path's pending DMA abort, with or without DMAR. */
  for(unsigned dmar=0;dmar<2;dmar++){
    init();dma[1].State=HAL_DMA_STATE_ABORT;dma[1].XferAbortCallback=UART_DMAAbortOnError;
    huart2.Instance->CR3=dmar?USART_CR3_DMAR:0;request(1);service(1,0);service(1,100);
    assert(abort_calls==0 && dma[1].XferAbortCallback==UART_DMAAbortOnError && !starts);
    dma_complete(&dma[1]);assert(sensor_rx_recovery[1].requested);
    abort_sync=1;service(1,200);service(1,201);assert(starts==1 && discontinued[1]==1);
  }
  /* A new error after recovery creates exactly one new source episode. */
  init();abort_sync=1;request(1);service(1,0);service(1,1);
  request(1);service(1,2);service(1,3);assert(discontinued[1]==2 && sensor_rx_recovery[1].restarts==2);
  /* Error ISR during arm cannot escape as a successful running stream. */
  init();abort_sync=1;request(1);service(1,0);arm_error=1;service(1,1);
  assert(uart_rx_recovery_blocked(&sensor_rx_recovery[1]) && !sensor_rx_recovery[1].restarts);
  arm_error=0;service(1,101);service(1,102);assert(sensor_rx_recovery[1].restarts==1);
  /* Unsigned deadline wrap and a late completion after timeout. */
  init();huart2.Instance->CR3=0;abort_status=HAL_BUSY;request(1);service(1,UINT32_MAX-49U);
  service(1,49);assert(abort_calls==1);abort_status=0;service(1,50);assert(abort_calls==2);
  service(1,150);assert(sensor_rx_recovery[1].abort_timeouts==1);dma_complete(&dma[1]);service(1,151);
  assert(sensor_rx_recovery[1].restarts==1 && discontinued[1]==1);
  test_baud_busy_race();
  puts("UART RX recovery: production HAL/adapter, isolation, callback, retry, baud busy race and wrap regressions passed");
  return 0;
}
