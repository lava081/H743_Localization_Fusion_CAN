#include "../Bootloader/boot_cycle_clock.h"
#include <assert.h>
#include <stdio.h>
boot_test_debug_t boot_test_debug;
boot_test_dwt_t boot_test_dwt;
static unsigned nops;static uint8_t progresses;
void boot_test_cycle_nop(void)
{
  nops++;
  if(progresses && (DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk))DWT->CYCCNT++;
}
static void reset(void)
{boot_test_debug=(boot_test_debug_t){0};boot_test_dwt=(boot_test_dwt_t){0};nops=0;progresses=0;}
int main(void)
{
  reset();DWT->LSR=3;progresses=1;
  assert(!boot_cycle_clock_start() && !nops && DWT->LAR==0xc5acce55U);
  reset();DWT->CTRL=DWT_CTRL_NOCYCCNT_Msk;progresses=1;
  assert(!boot_cycle_clock_start() && !nops);
  reset();
  assert(!boot_cycle_clock_start() && nops==1024 && DWT->CYCCNT==0);
  reset();progresses=1;DWT->LSR=1;
  assert(boot_cycle_clock_start() && nops==1 && DWT->CYCCNT==1);
  assert((CoreDebug->DEMCR&CoreDebug_DEMCR_TRCENA_Msk) &&
    (DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk) && DWT->LAR==0xc5acce55U);
  puts("Boot DWT: locked/unsupported/stopped fail bounded; real-progress probe accepted");return 0;
}
