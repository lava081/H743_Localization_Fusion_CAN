#ifndef GNSS_B_UART_BAUD_H
#define GNSS_B_UART_BAUD_H
#include <stdint.h>
/* B/USART3 only. Each call advances at most one hardware-changing operation.
 * Failure retains explicit ownership until a new MCU context; it never guesses
 * DMA quiescence or reuses buffers after an unconfirmed abort/ACK. */
enum { GNSS_B_BAUD_IDLE=0,GNSS_B_BAUD_RX_WAIT=1,GNSS_B_BAUD_DISABLED_WAIT=2,
  GNSS_B_BAUD_ENABLED_WAIT=3,GNSS_B_BAUD_FAILED=4 };
enum { GNSS_B_BAUD_OK=0,GNSS_B_BAUD_TIMEOUT=1,GNSS_B_BAUD_CLOCK=2,
  GNSS_B_BAUD_ABORT=3,GNSS_B_BAUD_CONFIG=4,GNSS_B_BAUD_START=5,
  GNSS_B_BAUD_ARGUMENT=6 };
typedef struct {
  int (*matches)(uint32_t,void *);
  int (*available)(void *);
  /* 1=our abort accepted, 0=another owner/busy; retry after yielding normal
   * RX recovery, -1=genuine error. Never replace another owner's callback. */
  int (*abort_rx)(void *);
  int (*rx_quiet)(void *);
  void (*disable)(void *);
  int (*disabled)(void *);
  int (*configure_enable)(uint32_t,void *);
  int (*enabled)(void *);
  int (*start_rx)(void *);
  void *user;
} gnss_b_uart_baud_ops_t;
typedef struct {
  uint8_t state,reason,pending;
  uint32_t target_baud,applied_baud;
  uint64_t started_us,last_us,next_abort_us;
} gnss_b_uart_baud_t;
/* Zero initialization is IDLE. Returns 1=completed, 0=pending, -1=failed.
 * A restore can retarget a pending switch before RX has been restarted.
 * The entire owned operation has one 100ms deadline, never renewed. */
int gnss_b_uart_baud_change(gnss_b_uart_baud_t *,uint32_t,uint64_t,
  const gnss_b_uart_baud_ops_t *);
uint8_t gnss_b_uart_baud_blocked(const gnss_b_uart_baud_t *);
#endif
