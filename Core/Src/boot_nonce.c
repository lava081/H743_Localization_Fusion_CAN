#include "main.h"
#include "boot_nonce.h"
#include "wire_v3.h"
#include <string.h>
/* Startup only. Every hardware wait has both an iteration and tick bound;
 * no fallback synthesized from UID/tick is ever called a unique boot nonce. */
uint8_t boot_nonce_generate(uint8_t nonce[16])
{
  uint8_t good=0;
  uint32_t began=HAL_GetTick(),previous=0;
  memset(nonce,0,16);
  RCC->CR|=RCC_CR_HSI48ON;
  for(unsigned n=0;n<1000000U && !(RCC->CR&RCC_CR_HSI48RDY);++n)
    if((uint32_t)(HAL_GetTick()-began)>=10U)goto done;
  if(!(RCC->CR&RCC_CR_HSI48RDY))goto done;
  __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
  __HAL_RCC_RNG_CLK_ENABLE();__HAL_RCC_RNG_FORCE_RESET();__HAL_RCC_RNG_RELEASE_RESET();
  RNG->CR=RNG_CR_RNGEN; /* Clock error detection remains enabled. */
  for(unsigned word=0;word<5U;++word) {
    uint8_t ready=0;
    for(unsigned tries=0;tries<100000U;++tries) {
      uint32_t status=RNG->SR;
      if(status&(RNG_SR_CECS|RNG_SR_SECS|RNG_SR_CEIS|RNG_SR_SEIS))goto done;
      if(status&RNG_SR_DRDY){ready=1;break;}
      if((uint32_t)(HAL_GetTick()-began)>=10U)goto done;
    }
    if(!ready)goto done;
    uint32_t value=RNG->DR;
    if(!value || (word && value==previous))goto done;
    previous=value;
    if(word)wire_v3_write_u32(nonce+4U*(word-1U),value);
  }
  good=1;
done:
  RNG->CR=0;
  if(!good)memset(nonce,0,16);
  return good;
}
