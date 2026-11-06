#ifndef GNSS_B_DIAGNOSTICS_H
#define GNSS_B_DIAGNOSTICS_H
#include "gnss_b_rover_init.h"
#include "gnss_b_uart_baud.h"
/* HELLO.capabilities compatibility extension. Bit8 declares the layout;
 * the four high nibbles are dynamic diagnostics, not capability flags. */
_Static_assert(GNSS_B_INIT_STALLED<16 && GNSS_B_INIT_PORT<16,"B init diagnostic nibble capacity");
_Static_assert(GNSS_B_BAUD_FAILED<16 && GNSS_B_BAUD_ARGUMENT<16,"B baud diagnostic nibble capacity");
/* Independent UART ownership: a failed/stalled B cannot block healthy A time
 * configuration. An initializer-owned A TX still excludes every A sender. */
static inline uint8_t gnss_b_normal_source_available(uint8_t source,
  const gnss_b_rover_init_t *s,const gnss_b_uart_baud_t *b)
{
  if(source>1U || s->state<GNSS_B_INIT_DONE || (s->tx_active && s->source==source))return 0;
  if(source==1U && (s->baud_unresolved || s->state==GNSS_B_INIT_STALLED || b->state!=GNSS_B_BAUD_IDLE))return 0;
  return 1;
}
static inline uint32_t gnss_b_hello_diagnostics(uint32_t base_capabilities,
  const gnss_b_rover_init_t *s,const gnss_b_uart_baud_t *b)
{
  /* Preserve collector-only bit1 and future independent capability bits. */
  return base_capabilities|UINT32_C(0x100)|
    ((uint32_t)(s->state&15U)<<16)|((uint32_t)(s->reason&15U)<<20)|
    ((uint32_t)(b->state&15U)<<24)|((uint32_t)(b->reason&15U)<<28);
}
#endif
