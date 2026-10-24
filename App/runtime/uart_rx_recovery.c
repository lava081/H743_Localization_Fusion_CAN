#include "uart_rx_recovery.h"
void uart_rx_recovery_request(uart_rx_recovery_t *s,uint32_t error)
{s->last_error=error;s->error_events++;s->requested=1;}
void uart_rx_recovery_complete(uart_rx_recovery_t *s)
{
  if(s->state==UART_RX_ABORT_WAIT)s->completed=1;
  else s->unexpected_callbacks++;
}
int uart_rx_recovery_blocked(const uart_rx_recovery_t *s)
{return s->state!=UART_RX_RUNNING || s->requested;}
static void start_abort(uart_rx_recovery_t *s,uint32_t now,const uart_rx_recovery_ops_t *ops)
{
  /* Publish first: HAL may deliver completion inside abort_receive(). */
  s->state=UART_RX_ABORT_WAIT;s->timeout_reported=0;
  s->deadline_ms=now+UART_RX_RECOVERY_RETRY_MS;s->abort_attempts++;
  s->last_abort_status=ops->abort_receive(ops->user);
  if(s->last_abort_status) {
    s->abort_failures++;
    /* If HAL delivered a callback despite an error return, still require the
     * actual callback + quiescence on a later service; do not overwrite it. */
    if(!s->completed)s->state=UART_RX_RETRY;
  }
}
void uart_rx_recovery_service(uart_rx_recovery_t *s,uint32_t now,
  uint8_t requested,uint8_t completed,const uart_rx_recovery_ops_t *ops)
{
  if(s->state==UART_RX_RUNNING) {
    if(!requested)return;
    s->episodes++;ops->discontinue(ops->user);start_abort(s,now,ops);return;
  }
  if(s->state==UART_RX_RETRY) {
    if((int32_t)(now-s->deadline_ms)>=0)start_abort(s,now,ops);
    return;
  }
  if(completed && requested) {
    /* A fresh error captured alongside completion cannot be lost at arm. */
    s->state=UART_RX_RETRY;s->deadline_ms=now+UART_RX_RECOVERY_RETRY_MS;return;
  }
  if(completed) {
    if(ops->ready(ops->user)) {
      s->arm_attempts++;s->last_arm_status=ops->start_receive(ops->user);
      if(!s->last_arm_status && !s->requested) {
        s->restarts++;s->state=UART_RX_RUNNING;
      } else {
        s->arm_failures++;s->state=UART_RX_RETRY;
        s->deadline_ms=now+UART_RX_RECOVERY_RETRY_MS;
      }
      return;
    }
    /* A callback alone is not proof that an orphan DMA has stopped. Never
     * rewrite HAL state/lock or reuse the buffer on an unsafe completion. */
    s->unsafe_completions++;s->state=UART_RX_RETRY;
    s->deadline_ms=now+UART_RX_RECOVERY_RETRY_MS;return;
  }
  if(!s->timeout_reported && (int32_t)(now-s->deadline_ms)>=0) {
    s->abort_timeouts++;s->timeout_reported=1;
  }
  /* One outstanding abort at a time. Late real completion can still recover;
   * absent completion stays visibly blocked, without overwriting its callback. */
}
