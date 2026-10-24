#include "gnss_tx_guard.h"
void gnss_tx_guard_init(gnss_tx_guard_t *g,gnss_correction_relay_t *r,
  gnss_time_config_t *c,gnss_tx_abort_fn abort,void *user)
{*g=(gnss_tx_guard_t){.relay=r,.configuration=c,.abort=abort,.user=user};}
void gnss_tx_guard_complete(gnss_tx_guard_t *g,uint8_t source,uint8_t ok)
{
  if(!g || source>1)return;
  g->abort_pending&=(uint8_t)~(1U<<source);
  uint8_t owner=gnss_relay_tx_complete(g->relay,source,ok);
  if(owner==GNSS_RELAY_TX_CONFIG)gnss_time_config_tx_complete(g->configuration,ok);
}
void gnss_tx_guard_service(gnss_tx_guard_t *g,uint64_t now)
{
  gnss_correction_relay_t *r=g->relay;gnss_time_config_t *c=g->configuration;
  if(r->tx_owner==GNSS_RELAY_TX_NONE)return;
  if(!r->stalled && !(r->tx_owner==GNSS_RELAY_TX_CONFIG && c->tx_active &&
      now>=c->sent_us && now-c->sent_us>GNSS_CONFIG_TX_US))return;
  uint8_t source=r->tx_source;if(source>1)return;
  uint8_t bit=(uint8_t)(1U<<source);
  if(!(g->abort_pending&bit) && g->abort) {
    /* HAL IT abort can invoke completion synchronously. Publish first; a
     * failed start retains ownership/pending and must not recycle bytes. */
    g->abort_pending|=bit;(void)g->abort(source,g->user);
  }
}
