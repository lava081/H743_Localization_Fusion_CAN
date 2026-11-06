#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "uart_rx_hal_boundary.h"
static UART_HandleTypeDef huart3,huart2;
static USART_TypeDef registers[2];
#define USART1 ((USART_TypeDef *)(uintptr_t)0x40011000U)
#define USART2 (&registers[0])
#define USART3 (&registers[1])
#define UART4 ((USART_TypeDef *)(uintptr_t)0x40004c00U)
#define UART5 ((USART_TypeDef *)(uintptr_t)0x40005000U)
#define USART6 ((USART_TypeDef *)(uintptr_t)0x40011400U)
#define UART7 ((USART_TypeDef *)(uintptr_t)0x40007800U)
#define UART8 ((USART_TypeDef *)(uintptr_t)0x40007c00U)
#define LPUART1 ((USART_TypeDef *)(uintptr_t)0x58000c00U)
#define UART_OVERSAMPLING_16 0U
#define UART_PRESCALER_DIV1 0U
#define HSI_VALUE 64000000U
#define CSI_VALUE 4000000U
#define LSE_VALUE 32768U
#define RCC_FLAG_HSIDIV 1U
#define RCC_PERIPHCLK_USART3 2U
#define __HAL_RCC_GET_FLAG(x) ((void)(x),hsi_div_flag)
#define __HAL_RCC_GET_HSI_DIVIDER() hsi_div_bits
#define __HAL_UART_ENABLE(u) ((u)->Instance->CR1|=1U)
typedef struct {uint32_t PLL2_Q_Frequency;} PLL2_ClocksTypeDef;
typedef struct {uint32_t PLL3_Q_Frequency;} PLL3_ClocksTypeDef;
static uint32_t clock_mux,pclk1,pclk2,pll2q,pll3q,hsi_div_flag,hsi_div_bits;
static unsigned old_query_calls;
static uint32_t HAL_RCC_GetPCLK1Freq(void){return pclk1;}
static uint32_t HAL_RCC_GetPCLK2Freq(void){return pclk2;}
static void HAL_RCCEx_GetPLL2ClockFreq(PLL2_ClocksTypeDef *p){p->PLL2_Q_Frequency=pll2q;}
static void HAL_RCCEx_GetPLL3ClockFreq(PLL3_ClocksTypeDef *p){p->PLL3_Q_Frequency=pll3q;}
/* The generator binds the actual RCCEx source function hash, verifies it has
 * no USART branch and its final unsupported branch returns zero. */
static uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint64_t selector)
{assert(selector==RCC_PERIPHCLK_USART3);old_query_calls++;return 0;}
#include "production_uart_clock_macro.inc"
#include "production_b_uart_clock.inc"
static void setup(void)
{
  memset(registers,0,sizeof(registers));memset(&huart2,0,sizeof(huart2));memset(&huart3,0,sizeof(huart3));
  huart2.Instance=USART2;huart3.Instance=USART3;huart3.Init.BaudRate=115200;
  registers[0].BRR=0xdecafbadU;registers[0].CR1=0xabcU;registers[0].RQR=0x123U;
  registers[1].BRR=0xdeadbeefU;clock_mux=0;pclk1=100000000U;pclk2=200000000U;
  pll2q=96000000U;pll3q=80000000U;hsi_div_flag=hsi_div_bits=old_query_calls=0;
}
static void a_unchanged(void)
{assert(registers[0].BRR==0xdecafbadU && registers[0].CR1==0xabcU && registers[0].RQR==0x123U);}
int main(void)
{
  (void)UART_DMAReceiveCplt;(void)UART_DMARxHalfCplt;(void)UART_DMAError;
  setup();assert(HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_USART3)==0);
  old_query_calls=0;
  assert(Gnss_B_KernelClock()==100000000U);
  assert(Gnss_B_Baud_Enable(38400,0)==1 && registers[1].BRR==2604 && huart3.Init.BaudRate==38400);
  assert((registers[1].CR1&1U) && (registers[1].RQR&UART_RXDATA_FLUSH_REQUEST));a_unchanged();
  assert(Gnss_B_Baud_Enable(115200,0)==1 && registers[1].BRR==868 && !old_query_calls);
  pclk1=96000000U;assert(Gnss_B_Baud_Enable(38400,0)==1 && registers[1].BRR==2500);
  setup();clock_mux=1;assert(Gnss_B_KernelClock()==96000000U);
  assert(Gnss_B_Baud_Enable(38400,0)==1 && registers[1].BRR==2500);
  clock_mux=2;assert(Gnss_B_KernelClock()==80000000U);
  assert(Gnss_B_Baud_Enable(38400,0)==1 && registers[1].BRR==2083);
  clock_mux=3;assert(Gnss_B_KernelClock()==64000000U);
  hsi_div_flag=1;hsi_div_bits=16;assert(Gnss_B_KernelClock()==16000000U);
  assert(Gnss_B_Baud_Enable(38400,0)==1 && registers[1].BRR==417);
  clock_mux=4;assert(Gnss_B_KernelClock()==4000000U);
  assert(Gnss_B_Baud_Enable(38400,0)==1 && registers[1].BRR==104);
  for(unsigned bad=0;bad<8;bad++) {
    setup();
    if(bad==0)clock_mux=99;
    if(bad==1)pclk1=0;
    if(bad==2)huart3.Init.OverSampling=1;
    if(bad==3)huart3.Init.ClockPrescaler=1;
    if(bad==4)clock_mux=5; /* LSE too slow, even though known mux. */
    if(bad==5)pclk1=1; /* BRR below16 */
    if(bad==6)pclk1=3000000000U; /* BRR above65535 */
    assert(!Gnss_B_Baud_Enable(bad==7?0:38400,0));
    assert(registers[1].BRR==0xdeadbeefU && !registers[1].CR1 && !registers[1].RQR);
    assert(huart3.Init.BaudRate==115200 && !old_query_calls);a_unchanged();
  }
  puts("B UART clock: actualHAL mux and production Enable, unsupportedRCC API, clock variants and reject gates passed");
  return 0;
}
