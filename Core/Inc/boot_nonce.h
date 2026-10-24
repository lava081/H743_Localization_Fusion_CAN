#ifndef BOOT_NONCE_H
#define BOOT_NONCE_H
#include <stdint.h>

/* Local startup diagnostics, not a serial ABI. The canonical wire contract is
 * protocol/h743/v3/h743.proto in the paired host project. No RNG data is kept. */
typedef enum {
  BOOT_NONCE_NOT_STARTED=0, BOOT_NONCE_OK=1, BOOT_NONCE_CLOCK_TIMEOUT=2,
  BOOT_NONCE_CLOCK_CONFIGURATION=3, BOOT_NONCE_CLOCK_ERROR=4,
  BOOT_NONCE_SEED_RECOVERY_LIMIT=5, BOOT_NONCE_TIMEOUT=6,
  BOOT_NONCE_ZERO_WORD=7, BOOT_NONCE_REPEATED_WORD=8
} boot_nonce_result_t;
typedef struct {
  uint32_t version,phase,result,rcc_cr,rcc_mux,rcc_gate,rng_cr,rng_status;
  uint32_t polls,seed_recoveries,clock_recoveries,discarded_words;
  uint32_t accepted_words,elapsed_ms,first_error_status,observed_status_bits;
  uint32_t failure_phase;
} boot_nonce_diagnostic_t;
extern volatile boot_nonce_diagnostic_t g_boot_nonce_diag;
uint8_t boot_nonce_generate(uint8_t nonce[16]);
#endif
