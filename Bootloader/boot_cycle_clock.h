#ifndef H743_BOOT_CYCLE_CLOCK_H
#define H743_BOOT_CYCLE_CLOCK_H
#ifdef BOOT_CYCLE_CLOCK_HOST_TEST
#include "boot_cycle_clock_test_port.h"
#else
#include "stm32h743xx.h"
#endif
/* Cortex-M7 DWT LAR/LSR: Arm DDI0489F section11.3. Startup-only, before
 * any cycle deadline or RNG HAL_GetTick use. No fabricated fallback time. */
static inline uint8_t boot_cycle_clock_start(void)
{
  CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR=UINT32_C(0xc5acce55);
  __DSB();__ISB();
  if((DWT->LSR&3U)==3U || (DWT->CTRL&DWT_CTRL_NOCYCCNT_Msk))return 0;
  DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
  __DSB();__ISB();
  if(!(CoreDebug->DEMCR&CoreDebug_DEMCR_TRCENA_Msk) || !(DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk))return 0;
  uint32_t first=DWT->CYCCNT;
  for(unsigned i=0;i<1024U;i++) {
    __NOP();if(DWT->CYCCNT!=first)return 1;
  }
  return 0;
}
#endif
