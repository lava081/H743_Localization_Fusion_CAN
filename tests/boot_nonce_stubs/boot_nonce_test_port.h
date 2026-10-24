#ifndef BOOT_NONCE_TEST_PORT_H
#define BOOT_NONCE_TEST_PORT_H
#include <stdint.h>
typedef struct {uint32_t CR,D2CCIP2R,AHB2ENR;} boot_nonce_test_rcc_t;
typedef struct {uint32_t CR;} boot_nonce_test_rng_t;
extern boot_nonce_test_rcc_t boot_nonce_test_rcc;
extern boot_nonce_test_rng_t boot_nonce_test_rng;
#define RCC (&boot_nonce_test_rcc)
#define RNG (&boot_nonce_test_rng)
#define RCC_CR_HSI48ON (1U<<12)
#define RCC_CR_HSI48RDY (1U<<13)
#define RCC_D2CCIP2R_RNGSEL (3U<<8)
#define RCC_RNGCLKSOURCE_HSI48 0U
#define RCC_AHB2ENR_RNGEN (1U<<6)
#define RNG_CR_RNGEN (1U<<2)
#define RNG_SR_DRDY (1U<<0)
#define RNG_SR_CECS (1U<<1)
#define RNG_SR_SECS (1U<<2)
#define RNG_SR_CEIS (1U<<5)
#define RNG_SR_SEIS (1U<<6)
uint32_t HAL_GetTick(void);
uint32_t boot_nonce_test_status(void);
uint32_t boot_nonce_test_data(void);
void boot_nonce_test_clear(uint32_t mask);
void boot_nonce_test_config(uint32_t selection);
void boot_nonce_test_enable(void);
void boot_nonce_test_reset(unsigned on);
#define BOOT_NONCE_STATUS() boot_nonce_test_status()
#define BOOT_NONCE_DATA() boot_nonce_test_data()
#define BOOT_NONCE_CLEAR(mask) boot_nonce_test_clear(mask)
#define __HAL_RCC_RNG_CONFIG(selection) boot_nonce_test_config(selection)
#define __HAL_RCC_RNG_CLK_ENABLE() boot_nonce_test_enable()
#define __HAL_RCC_RNG_FORCE_RESET() boot_nonce_test_reset(1)
#define __HAL_RCC_RNG_RELEASE_RESET() boot_nonce_test_reset(0)
#endif
