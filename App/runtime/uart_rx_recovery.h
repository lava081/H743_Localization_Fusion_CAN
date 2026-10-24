#ifndef UART_RX_RECOVERY_H
#define UART_RX_RECOVERY_H
#include <stdint.h>
#define UART_RX_RECOVERY_RETRY_MS 100U
enum { UART_RX_RUNNING=0,UART_RX_ABORT_WAIT=1,UART_RX_RETRY=2 };
typedef struct {
  volatile uint8_t requested,completed,state;
  uint8_t timeout_reported;
  uint32_t deadline_ms;
  volatile uint32_t error_events,last_error,unexpected_callbacks;
  uint32_t episodes,abort_attempts,abort_failures,abort_timeouts;
  uint32_t unsafe_completions,arm_attempts,arm_failures,restarts;
  int32_t last_abort_status,last_arm_status;
} uart_rx_recovery_t;
/* All operations are bounded, nonblocking and RX-only. ready must check the
 * actual UART/DMA state and disabled stream, not just an abort API return. */
typedef struct {
  void (*discontinue)(void *);
  int (*abort_receive)(void *);
  int (*ready)(void *);
  int (*start_receive)(void *);
  void *user;
} uart_rx_recovery_ops_t;
/* ISR: scalar publication only. Main calls service; caller serializes taking
 * publication flags using its existing short IRQ-mask scalar snapshot. */
void uart_rx_recovery_request(uart_rx_recovery_t *,uint32_t error);
void uart_rx_recovery_complete(uart_rx_recovery_t *);
int uart_rx_recovery_blocked(const uart_rx_recovery_t *);
/* Main snapshots and clears requested/completed with IRQs masked, then calls
 * service with those flags after restoring IRQs. No HAL under the mask. */
void uart_rx_recovery_service(uart_rx_recovery_t *,uint32_t now_ms,
  uint8_t requested,uint8_t completed,const uart_rx_recovery_ops_t *);
#endif
