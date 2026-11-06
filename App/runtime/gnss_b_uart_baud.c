#include "gnss_b_uart_baud.h"
static int fail(gnss_b_uart_baud_t *s,uint8_t reason)
{s->state=GNSS_B_BAUD_FAILED;s->reason=reason;return -1;}
uint8_t gnss_b_uart_baud_blocked(const gnss_b_uart_baud_t *s)
{return s && s->state!=GNSS_B_BAUD_IDLE;}
int gnss_b_uart_baud_change(gnss_b_uart_baud_t *s,uint32_t baud,uint64_t now,
  const gnss_b_uart_baud_ops_t *o)
{
  if(!s || !o)return -1;
  if(s->state==GNSS_B_BAUD_FAILED)return -1;
  if(baud!=115200U && baud!=38400U)return fail(s,GNSS_B_BAUD_ARGUMENT);
  if((s->state!=GNSS_B_BAUD_IDLE || s->pending) &&
      (now<s->last_us || now<s->started_us))return fail(s,GNSS_B_BAUD_CLOCK);
  s->last_us=now;
  if((s->state!=GNSS_B_BAUD_IDLE || s->pending) &&
      now-s->started_us>UINT64_C(100000))return fail(s,GNSS_B_BAUD_TIMEOUT);
  s->target_baud=baud;
  if(s->state==GNSS_B_BAUD_IDLE) {
    if(o->matches(baud,o->user)) {s->pending=0;return 1;}
    if(!s->pending) {s->pending=1;s->started_us=now;s->next_abort_us=now;}
    if(!o->available(o->user))return 0;
    if(now<s->next_abort_us)return 0;
    /* Publish ownership before HAL can complete synchronously. A lost
     * precondition (error IRQ/DMA abort between available and abort_rx) is
     * pending, not a permanent hardware failure. Release the B ownership
     * again so the original error callback/recovery can finish. */
    s->state=GNSS_B_BAUD_RX_WAIT;
    int accepted=o->abort_rx(o->user);
    if(accepted<0)return fail(s,GNSS_B_BAUD_ABORT);
    if(!accepted) {
      s->state=GNSS_B_BAUD_IDLE;
      s->next_abort_us=now>UINT64_MAX-UINT64_C(5000)?UINT64_MAX:now+UINT64_C(5000);
    }
    return 0;
  }
  if(s->state==GNSS_B_BAUD_RX_WAIT) {
    if(!o->rx_quiet(o->user))return 0;
    o->disable(o->user);s->state=GNSS_B_BAUD_DISABLED_WAIT;return 0;
  }
  if(s->state==GNSS_B_BAUD_DISABLED_WAIT) {
    if(!o->disabled(o->user))return 0;
    if(!o->configure_enable(baud,o->user))return fail(s,GNSS_B_BAUD_CONFIG);
    s->applied_baud=baud;s->state=GNSS_B_BAUD_ENABLED_WAIT;return 0;
  }
  if(!o->enabled(o->user))return 0;
  if(s->applied_baud!=baud) {
    /* RX is still quiescent: restore never starts DMA at the old probe baud. */
    o->disable(o->user);s->state=GNSS_B_BAUD_DISABLED_WAIT;return 0;
  }
  if(!o->start_rx(o->user))return fail(s,GNSS_B_BAUD_START);
  s->state=GNSS_B_BAUD_IDLE;s->reason=GNSS_B_BAUD_OK;s->pending=0;return 1;
}
