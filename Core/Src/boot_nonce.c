#ifdef BOOT_NONCE_HOST_TEST
#include "boot_nonce_test_port.h"
#else
#include "main.h"
#define BOOT_NONCE_STATUS() (RNG->SR)
#define BOOT_NONCE_DATA() (RNG->DR)
#define BOOT_NONCE_CLEAR(mask) (RNG->SR=~(mask)&(RNG_SR_CEIS|RNG_SR_SEIS))
#endif
#include "boot_nonce.h"
#include <string.h>

/* Canonical session contract: protocol/h743/v3/h743.proto (paired host).
 * Startup only, before sensor DMA/CAN starts. RM0433 Rev8 34.3.7 specifies
 * clearing SEIS, discarding twelve DR words, then checking SEIS to recover the
 * legacy H743 RNG pipeline. Neither UID/tick nor an unhealthy RNG is entropy.
 * Clock error detection remains enabled. Total tick and poll budgets apply to
 * oscillator readiness, startup health recovery and all five healthy reads. */
#define NONCE_BUDGET_MS 20U
#define NONCE_POLL_LIMIT 1000000U
#define NONCE_SEED_RECOVERY_LIMIT 2U
#define NONCE_CLOCK_RECOVERY_LIMIT 2U
#define RNG_HEALTH_ERRORS (RNG_SR_CECS|RNG_SR_SECS|RNG_SR_CEIS|RNG_SR_SEIS)

volatile boot_nonce_diagnostic_t g_boot_nonce_diag;

static uint8_t budget(uint32_t began)
{
  g_boot_nonce_diag.elapsed_ms=(uint32_t)(HAL_GetTick()-began);
  if(g_boot_nonce_diag.polls>=NONCE_POLL_LIMIT ||
     g_boot_nonce_diag.elapsed_ms>=NONCE_BUDGET_MS) {
    g_boot_nonce_diag.result=BOOT_NONCE_TIMEOUT;return 0;
  }
  ++g_boot_nonce_diag.polls;return 1;
}

static uint32_t status(void)
{
  uint32_t value=BOOT_NONCE_STATUS();g_boot_nonce_diag.rng_status=value;
  g_boot_nonce_diag.observed_status_bits|=value;
  if((value&RNG_HEALTH_ERRORS) && !g_boot_nonce_diag.first_error_status)
    g_boot_nonce_diag.first_error_status=value;
  return value;
}

static void snapshot(void)
{
  g_boot_nonce_diag.rcc_cr=RCC->CR;
  g_boot_nonce_diag.rcc_mux=RCC->D2CCIP2R;
  g_boot_nonce_diag.rcc_gate=RCC->AHB2ENR;
  g_boot_nonce_diag.rng_cr=RNG->CR;
}

static uint8_t recover_seed(uint32_t began)
{
  if(g_boot_nonce_diag.seed_recoveries>=NONCE_SEED_RECOVERY_LIMIT) {
    g_boot_nonce_diag.result=BOOT_NONCE_SEED_RECOVERY_LIMIT;return 0;
  }
  ++g_boot_nonce_diag.seed_recoveries;g_boot_nonce_diag.phase=3;
  BOOT_NONCE_CLEAR(RNG_SR_SEIS);
  /* RM0433 requires exactly twelve discarded reads, not twelve accepted
   * samples. DR may be zero while the seed-error pipeline is being flushed. */
  for(unsigned i=0;i<12U;++i) {
    if(!budget(began))return 0;
    (void)BOOT_NONCE_DATA();++g_boot_nonce_diag.discarded_words;
  }
  while(budget(began)) {
    uint32_t value=status();
    if(value&RNG_SR_CECS) {g_boot_nonce_diag.result=BOOT_NONCE_CLOCK_ERROR;return 0;}
    if(value&RNG_SR_SEIS)return 1; /* The caller retries the whole sequence. */
    if(!(value&RNG_SR_SECS))return 1;
  }
  return 0;
}

uint8_t boot_nonce_generate(uint8_t nonce[16])
{
  uint8_t good=0;uint32_t previous=0,word=0,began=HAL_GetTick();
  memset(nonce,0,16);
  g_boot_nonce_diag=(boot_nonce_diagnostic_t){.version=1,.phase=1};
  RCC->CR|=RCC_CR_HSI48ON;
  while(!(RCC->CR&RCC_CR_HSI48RDY)) {
    if(!budget(began)) {g_boot_nonce_diag.result=BOOT_NONCE_CLOCK_TIMEOUT;goto done;}
  }
  __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
  __HAL_RCC_RNG_CLK_ENABLE();
  __HAL_RCC_RNG_FORCE_RESET();__HAL_RCC_RNG_RELEASE_RESET();
  if(!(RCC->CR&RCC_CR_HSI48RDY) ||
     (RCC->D2CCIP2R&RCC_D2CCIP2R_RNGSEL)!=RCC_RNGCLKSOURCE_HSI48 ||
     !(RCC->AHB2ENR&RCC_AHB2ENR_RNGEN)) {
    g_boot_nonce_diag.result=BOOT_NONCE_CLOCK_CONFIGURATION;goto done;
  }
  RNG->CR=RNG_CR_RNGEN;g_boot_nonce_diag.phase=2;
  while(word<5U && budget(began)) {
    g_boot_nonce_diag.phase=2;
    uint32_t health=status();
    if(health&RNG_SR_CECS) {g_boot_nonce_diag.result=BOOT_NONCE_CLOCK_ERROR;goto done;}
    if(health&(RNG_SR_SEIS|RNG_SR_SECS)) {
      if(!recover_seed(began))goto done;
      memset(nonce,0,16);word=0;previous=0;g_boot_nonce_diag.accepted_words=0;
      continue;
    }
    if(health&RNG_SR_CEIS) {
      if(g_boot_nonce_diag.clock_recoveries>=NONCE_CLOCK_RECOVERY_LIMIT) {
        g_boot_nonce_diag.result=BOOT_NONCE_CLOCK_ERROR;goto done;
      }
      ++g_boot_nonce_diag.clock_recoveries;
      BOOT_NONCE_CLEAR(RNG_SR_CEIS);
      memset(nonce,0,16);word=0;previous=0;g_boot_nonce_diag.accepted_words=0;
      continue;
    }
    if(!(health&RNG_SR_DRDY))continue;
    uint32_t value=BOOT_NONCE_DATA();
    /* An error between SR polling and DR reading invalidates the complete
     * candidate. A subsequent healthy sample never retroactively repairs it. */
    if(status()&RNG_HEALTH_ERRORS) {
      memset(nonce,0,16);word=0;previous=0;g_boot_nonce_diag.accepted_words=0;
      continue;
    }
    if(!value) {g_boot_nonce_diag.result=BOOT_NONCE_ZERO_WORD;goto done;}
    if(word && value==previous) {g_boot_nonce_diag.result=BOOT_NONCE_REPEATED_WORD;goto done;}
    previous=value;
    if(word) {
      for(unsigned byte=0;byte<4U;++byte)
        nonce[4U*(word-1U)+byte]=(uint8_t)(value>>(8U*byte));
      ++g_boot_nonce_diag.accepted_words;
    } else ++g_boot_nonce_diag.discarded_words;
    ++word;
  }
  if(word==5U) {good=1;g_boot_nonce_diag.result=BOOT_NONCE_OK;}
done:
  snapshot();RNG->CR=0;
  g_boot_nonce_diag.elapsed_ms=(uint32_t)(HAL_GetTick()-began);
  g_boot_nonce_diag.failure_phase=good?0U:g_boot_nonce_diag.phase;
  g_boot_nonce_diag.phase=4;
  if(!good)memset(nonce,0,16);
  return good;
}
