#include "boot_nonce_test_port.h"
#include "boot_nonce.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum scenario {GOOD,SEED_START,PERSIST_SEED,CEIS_START,CLOCK_ERROR,
 STALLED,STALLED_TICK,OSCILLATOR_BAD,CONFIG_BAD,ZERO_WORD,REPEAT_WORD,
 SEED_DURING_READ,CEIS_DURING_READ,SECS_PENDING};
boot_nonce_test_rcc_t boot_nonce_test_rcc;
boot_nonce_test_rng_t boot_nonce_test_rng;
static enum scenario mode;
static unsigned tick_calls,data_calls,clear_seed_calls,clear_clock_calls;
static unsigned drain_remaining,drained,reset_on,reset_off,clock_on,mux_set;
static unsigned injected,seed_cleared,clock_cleared,status_calls;
static uint32_t clock_base;

uint32_t HAL_GetTick(void)
{
 ++tick_calls;
 if(mode==STALLED_TICK)return clock_base;
 /* Tick is independent of poll iterations. Normal hardware readiness needs
  * only a handful of calls; stalled conditions reach the absolute20ms bound. */
 return clock_base+tick_calls/4U;
}
void boot_nonce_test_config(uint32_t selection)
{
 assert(selection==0);++mux_set;
 if(mode!=CONFIG_BAD)RCC->D2CCIP2R=selection;
}
void boot_nonce_test_enable(void){++clock_on;RCC->AHB2ENR|=RCC_AHB2ENR_RNGEN;}
void boot_nonce_test_reset(unsigned on)
{
 if(on)++reset_on;else ++reset_off;
}
void boot_nonce_test_clear(uint32_t mask)
{
 assert(RNG->CR==RNG_CR_RNGEN);
 assert(mask==RNG_SR_CEIS || mask==RNG_SR_SEIS);
 if(mask==RNG_SR_SEIS){++clear_seed_calls;seed_cleared=1;drain_remaining=12;}
 else {++clear_clock_calls;clock_cleared=1;}
}
uint32_t boot_nonce_test_status(void)
{
 ++status_calls;assert(RNG->CR==RNG_CR_RNGEN);
 if(mode==CLOCK_ERROR)return RNG_SR_CECS|RNG_SR_CEIS;
 if(mode==PERSIST_SEED)return RNG_SR_SECS|RNG_SR_SEIS;
 if(mode==SEED_START && !seed_cleared)return RNG_SR_SEIS|RNG_SR_SECS;
 if(mode==SECS_PENDING && !seed_cleared)return RNG_SR_SECS;
 if((mode==SEED_DURING_READ && injected && !seed_cleared))return RNG_SR_SEIS;
 if(mode==CEIS_START && !clock_cleared)return RNG_SR_CEIS;
 if(mode==CEIS_DURING_READ && injected && !clock_cleared)return RNG_SR_CEIS;
 if(mode==STALLED || mode==STALLED_TICK)return 0;
 if(drain_remaining)return RNG_SR_SECS;
 return RNG_SR_DRDY;
}
uint32_t boot_nonce_test_data(void)
{
 ++data_calls;assert(RNG->CR==RNG_CR_RNGEN);
 if(drain_remaining){--drain_remaining;++drained;return 0;}
 if(mode==ZERO_WORD && data_calls==3)return 0;
 if(mode==REPEAT_WORD && data_calls==3)return 0x10203042U;
 if((mode==SEED_DURING_READ || mode==CEIS_DURING_READ) && data_calls==3)injected=1;
 return 0x10203040U+data_calls;
}
static void setup(enum scenario selected)
{
 mode=selected;memset(&boot_nonce_test_rcc,0,sizeof boot_nonce_test_rcc);
 memset(&boot_nonce_test_rng,0,sizeof boot_nonce_test_rng);
 RCC->CR=selected==OSCILLATOR_BAD?0:RCC_CR_HSI48RDY;
 RCC->D2CCIP2R=RCC_D2CCIP2R_RNGSEL;
 tick_calls=data_calls=clear_seed_calls=clear_clock_calls=0;
 drain_remaining=drained=reset_on=reset_off=clock_on=mux_set=0;
 injected=seed_cleared=clock_cleared=status_calls=0;clock_base=0;
}
static void failed(enum scenario selected,uint32_t reason)
{
 setup(selected);uint8_t nonce[16];memset(nonce,0xa5,sizeof nonce);
 assert(boot_nonce_generate(nonce)==0);
 uint8_t zero[16]={0};assert(!memcmp(nonce,zero,16));
 assert(g_boot_nonce_diag.result==reason);
 assert(g_boot_nonce_diag.phase==4 && g_boot_nonce_diag.failure_phase!=0);
 assert(RNG->CR==0);
 assert(g_boot_nonce_diag.polls<=1000000U);
}
static void success(enum scenario selected)
{
 setup(selected);uint8_t nonce[16];
 assert(boot_nonce_generate(nonce)==1);
 assert(g_boot_nonce_diag.result==BOOT_NONCE_OK);
 assert(g_boot_nonce_diag.accepted_words==4 && g_boot_nonce_diag.failure_phase==0);
 assert(RNG->CR==0 && mux_set==1 && clock_on==1 && reset_on==1 && reset_off==1);
 /* Complete sixteen-byte candidate consists of the final four new words. */
 for(unsigned i=0;i<4;++i){uint32_t expected=0x10203040U+data_calls-3U+i;
  for(unsigned b=0;b<4;++b)assert(nonce[4*i+b]==(uint8_t)(expected>>(8*b)));}
 if(selected==SEED_START || selected==SECS_PENDING || selected==SEED_DURING_READ) {
  assert(clear_seed_calls==1 && drained==12);
  assert(g_boot_nonce_diag.seed_recoveries==1 && g_boot_nonce_diag.first_error_status);
 }
 if(selected==CEIS_START || selected==CEIS_DURING_READ) {
  assert(clear_clock_calls==1 && g_boot_nonce_diag.clock_recoveries==1);
  assert(g_boot_nonce_diag.first_error_status&RNG_SR_CEIS);
 }
}
int main(void)
{
 success(GOOD);success(SEED_START);success(SECS_PENDING);
 success(SEED_DURING_READ);success(CEIS_START);success(CEIS_DURING_READ);
 failed(CLOCK_ERROR,BOOT_NONCE_CLOCK_ERROR);
 failed(PERSIST_SEED,BOOT_NONCE_SEED_RECOVERY_LIMIT);
 assert(clear_seed_calls==2 && drained==24);
 failed(STALLED,BOOT_NONCE_TIMEOUT);
 failed(STALLED_TICK,BOOT_NONCE_TIMEOUT);
 assert(g_boot_nonce_diag.polls==1000000U && tick_calls>=1000000U);
 failed(OSCILLATOR_BAD,BOOT_NONCE_CLOCK_TIMEOUT);
 assert(!data_calls && !clock_on);
 failed(CONFIG_BAD,BOOT_NONCE_CLOCK_CONFIGURATION);
 failed(ZERO_WORD,BOOT_NONCE_ZERO_WORD);
 failed(REPEAT_WORD,BOOT_NONCE_REPEATED_WORD);
 setup(GOOD);clock_base=UINT32_MAX-1U;uint8_t nonce[16];
 assert(boot_nonce_generate(nonce)==1); /* Tick wrap uses unsigned age. */
 puts("boot nonce hardware-health recovery, failure and budget cases passed");
 return 0;
}
