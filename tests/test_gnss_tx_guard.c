#include "gnss_tx_guard.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static gnss_tx_guard_t guard;
static unsigned aborts,starts;static uint8_t synchronous_abort,fail_abort;
static int uart_send(uint8_t source,const uint8_t *p,size_t n,void *unused)
{(void)source;(void)unused;assert(p && n);starts++;return 1;}
static int config_send(const uint8_t *p,size_t n,void *user)
{return gnss_relay_send_config(user,p,n);}
static int uart_abort(uint8_t source,void *unused)
{
  (void)unused;aborts++;assert(guard.abort_pending&(1U<<source));
  if(synchronous_abort)gnss_tx_guard_complete(&guard,source,0);
  return !fail_abort;
}
int main(void)
{
  gnss_correction_relay_t relay;gnss_time_config_t config;
  uint8_t moving[5]={1,2,3,4,5},rover[5]={6,7,8,9,10};
  gnss_relay_init(&relay,uart_send,0,moving,rover,1000);
  gnss_time_config_init(&config,config_send,&relay,1000);
  gnss_tx_guard_init(&guard,&relay,&config,uart_abort,0);
  gnss_time_config_service(&config,1000);
  assert(starts==1 && relay.tx_owner==GNSS_RELAY_TX_CONFIG && config.tx_active);
  uint8_t before[GNSS_CONFIG_TX_BYTES];memcpy(before,config.tx,sizeof(before));
  /* A receive stream fault is not a transfer completion. Both real modules
   * revoke proof but retain their actual IT owner and persistent bytes. */
  gnss_time_config_observe(&config,0,0xff,0xff,0,0,2000,0,2);
  gnss_relay_observe(&relay,0,0xff,0xff,0,0,2000,0,2);
  assert(relay.tx_owner==GNSS_RELAY_TX_CONFIG && config.tx_active);
  assert(!memcmp(before,config.tx,sizeof(before)));
  synchronous_abort=1;gnss_tx_guard_service(&guard,32001);
  assert(aborts==1 && !guard.abort_pending && config.tx_active && config.tx_result==2 && relay.tx_owner==GNSS_RELAY_TX_NONE);
  gnss_time_config_service(&config,32001);assert(starts==1 && !config.tx_active);
  /* A stalled RTCM frame is immutable until a real delayed abort callback. */
  relay.tx_owner=GNSS_RELAY_TX_RTCM;relay.tx_source=1;relay.stalled=1;
  relay.status.state=GNSS_RELAY_SENDING;relay.total=100;
  memset(relay.frame,0x5a,100);synchronous_abort=0;fail_abort=1;
  gnss_tx_guard_service(&guard,40000);assert(aborts==2 && guard.abort_pending==2);
  gnss_tx_guard_service(&guard,1000000);assert(aborts==2 && relay.tx_owner==GNSS_RELAY_TX_RTCM);
  gnss_relay_close(&relay);assert(relay.total==100 && relay.frame[0]==0x5a);
  gnss_tx_guard_complete(&guard,0,0);assert(relay.tx_owner==GNSS_RELAY_TX_RTCM && guard.abort_pending==2);
  gnss_tx_guard_complete(&guard,1,0);assert(!guard.abort_pending && relay.tx_owner==GNSS_RELAY_TX_RTCM);
  gnss_relay_service(&relay,1000000,1);assert(relay.tx_owner==GNSS_RELAY_TX_NONE && !relay.total);
  /* Once released, a new IT owner is gated normally; duplicate no-owner
   * completion cannot synthesize a success or release any future buffer. */
  unsigned completed=relay.status.tx_completed;
  gnss_tx_guard_complete(&guard,1,1);assert(relay.status.tx_completed==completed);
  puts("GNSS TX guard: RX fault preserves config/RTCM bytes, sync and delayed abort ownership, failed abort and source gates passed");
  return 0;
}
