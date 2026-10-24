#ifndef GNSS_TX_GUARD_H
#define GNSS_TX_GUARD_H
#include "gnss_correction_relay.h"
#include "gnss_time_config.h"
/* Main owns service. ISR completion publishes scalars through existing owners.
 * RX errors do not call complete: they do not terminate an independent IT TX. */
typedef int (*gnss_tx_abort_fn)(uint8_t source,void *);
typedef struct {
  gnss_correction_relay_t *relay;gnss_time_config_t *configuration;
  gnss_tx_abort_fn abort;void *user;volatile uint8_t abort_pending;
} gnss_tx_guard_t;
void gnss_tx_guard_init(gnss_tx_guard_t *,gnss_correction_relay_t *,gnss_time_config_t *,gnss_tx_abort_fn,void *);
void gnss_tx_guard_service(gnss_tx_guard_t *,uint64_t now_us);
/* Only actual TC or HAL AbortTransmitCplt may call this; never RX error. */
void gnss_tx_guard_complete(gnss_tx_guard_t *,uint8_t source,uint8_t success);
#endif
