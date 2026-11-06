#include "gnss_b_diagnostics.h"
#include <assert.h>
#include <stdio.h>
typedef struct {
  unsigned aborts,disables,configs,starts;
  uint32_t baud;
  int available,quiet,disabled,enabled,abort_ok,config_ok,start_ok,receiving;
} hardware_t;
static int matches(uint32_t baud,void *p)
{hardware_t *h=p;return h->baud==baud && h->receiving;}
static int available(void *p){return ((hardware_t *)p)->available;}
static int abort_rx(void *p){hardware_t *h=p;h->aborts++;h->receiving=0;return h->abort_ok;}
static int quiet(void *p){return ((hardware_t *)p)->quiet;}
static void disable(void *p){((hardware_t *)p)->disables++;}
static int disabled(void *p){return ((hardware_t *)p)->disabled;}
static int configure(uint32_t baud,void *p)
{hardware_t *h=p;h->configs++;h->baud=baud;return h->config_ok;}
static int enabled(void *p){return ((hardware_t *)p)->enabled;}
static int start(void *p)
{hardware_t *h=p;h->starts++;h->receiving=h->start_ok;return h->start_ok;}
static gnss_b_uart_baud_ops_t ops(hardware_t *h)
{return (gnss_b_uart_baud_ops_t){matches,available,abort_rx,quiet,disable,disabled,configure,enabled,start,h};}
static hardware_t hardware(void)
{return (hardware_t){.baud=115200,.available=1,.abort_ok=1,.config_ok=1,.start_ok=1,.receiving=1};}
int main(void)
{
  gnss_b_uart_baud_t s={0};hardware_t h=hardware();gnss_b_uart_baud_ops_t o=ops(&h);
  assert(gnss_b_uart_baud_change(&s,115200,0,&o)==1 && !h.aborts);
  h.available=0;assert(!gnss_b_uart_baud_change(&s,38400,1,&o) && !h.aborts);
  h.available=1;assert(!gnss_b_uart_baud_change(&s,38400,2,&o) && h.aborts==1);
  for(unsigned i=3;i<8;i++)assert(!gnss_b_uart_baud_change(&s,38400,i,&o));
  assert(!h.disables && !h.configs && !h.starts && gnss_b_uart_baud_blocked(&s));
  h.quiet=1;assert(!gnss_b_uart_baud_change(&s,38400,8,&o) && h.disables==1);
  assert(!gnss_b_uart_baud_change(&s,38400,9,&o) && !h.configs);
  h.disabled=1;assert(!gnss_b_uart_baud_change(&s,38400,10,&o) && h.configs==1);
  h.enabled=1;
  /* Restore retargets an in-progress switch while RX remains quiescent. */
  assert(!gnss_b_uart_baud_change(&s,115200,11,&o) && h.disables==2 && !h.starts);
  assert(!gnss_b_uart_baud_change(&s,115200,12,&o) && h.configs==2);
  assert(gnss_b_uart_baud_change(&s,115200,13,&o)==1 && h.starts==1 && h.baud==115200);
  assert(!gnss_b_uart_baud_blocked(&s));
  for(unsigned failure=0;failure<5;failure++) {
    s=(gnss_b_uart_baud_t){0};h=hardware();o=ops(&h);
    if(failure==0)h.abort_ok=-1;
    int result=gnss_b_uart_baud_change(&s,38400,100,&o);
    if(failure==0)assert(result==-1 && s.reason==GNSS_B_BAUD_ABORT);
    if(failure==1)assert(gnss_b_uart_baud_change(&s,115200,100101,&o)==-1 && s.reason==GNSS_B_BAUD_TIMEOUT);
    if(failure==2)assert(gnss_b_uart_baud_change(&s,115200,99,&o)==-1 && s.reason==GNSS_B_BAUD_CLOCK);
    if(failure>=3) {
      h.quiet=h.disabled=h.enabled=1;
      assert(!gnss_b_uart_baud_change(&s,38400,101,&o));
      h.config_ok=failure!=3;
      result=gnss_b_uart_baud_change(&s,38400,102,&o);
      if(failure==3)assert(result==-1 && s.reason==GNSS_B_BAUD_CONFIG);
      else {h.start_ok=0;assert(gnss_b_uart_baud_change(&s,38400,103,&o)==-1 && s.reason==GNSS_B_BAUD_START);}
    }
    assert(s.state==GNSS_B_BAUD_FAILED && gnss_b_uart_baud_blocked(&s));
    unsigned before=h.aborts+h.disables+h.configs+h.starts;
    assert(gnss_b_uart_baud_change(&s,115200,200000,&o)==-1);
    assert(before==h.aborts+h.disables+h.configs+h.starts);
  }
  /* Busy between available and abort is a bounded yield, not ERROR/success.
   * No baud write or DMA rearm occurs while another RX owner is active. */
  s=(gnss_b_uart_baud_t){0};h=hardware();o=ops(&h);h.abort_ok=0;
  assert(!gnss_b_uart_baud_change(&s,38400,100,&o));
  assert(s.pending && !gnss_b_uart_baud_blocked(&s) && h.aborts==1);
  for(unsigned t=101;t<5100;t++)assert(!gnss_b_uart_baud_change(&s,38400,t,&o));
  assert(h.aborts==1 && !h.disables && !h.configs && !h.starts);
  h.abort_ok=1;
  assert(!gnss_b_uart_baud_change(&s,38400,5100,&o) && h.aborts==2);
  assert(gnss_b_uart_baud_blocked(&s));
  h.quiet=h.disabled=h.enabled=1;
  assert(!gnss_b_uart_baud_change(&s,38400,5101,&o));
  assert(!gnss_b_uart_baud_change(&s,38400,5102,&o));
  assert(gnss_b_uart_baud_change(&s,38400,5103,&o)==1 && !s.pending);
  s=(gnss_b_uart_baud_t){0};h=hardware();o=ops(&h);h.abort_ok=0;
  for(uint64_t t=100;t<=100100;t+=1000)assert(!gnss_b_uart_baud_change(&s,38400,t,&o));
  assert(h.aborts<=21 && !h.disables && !h.configs && !h.starts);
  assert(gnss_b_uart_baud_change(&s,38400,100101,&o)==-1 && s.reason==GNSS_B_BAUD_TIMEOUT);
  gnss_b_rover_init_t init={.state=GNSS_B_INIT_DONE};s=(gnss_b_uart_baud_t){0};
  uint32_t d=gnss_b_hello_diagnostics(1,&init,&s);
  assert((d&0x101U)==0x101U && ((d>>16)&15U)==GNSS_B_INIT_DONE && !(d>>20));
  d=gnss_b_hello_diagnostics(3U,&init,&s);
  assert((d&3U)==3U); /* Preserve collector-only and host-DMA capability together. */
  init.state=GNSS_B_INIT_FAILED;init.reason=GNSS_B_INIT_BAUD;s.state=GNSS_B_BAUD_FAILED;s.reason=GNSS_B_BAUD_TIMEOUT;
  d=gnss_b_hello_diagnostics(0,&init,&s);
  assert((d&0x101U)==0x100U && ((d>>16)&15U)==GNSS_B_INIT_FAILED &&
    ((d>>20)&15U)==GNSS_B_INIT_BAUD && ((d>>24)&15U)==GNSS_B_BAUD_FAILED && (d>>28)==GNSS_B_BAUD_TIMEOUT);
  assert(gnss_b_normal_source_available(0,&init,&s) && !gnss_b_normal_source_available(1,&init,&s));
  init.state=GNSS_B_INIT_STALLED;init.tx_active=1;init.source=1;
  assert(gnss_b_normal_source_available(0,&init,&s) && !gnss_b_normal_source_available(1,&init,&s));
  init.source=0;assert(!gnss_b_normal_source_available(0,&init,&s));
  init=(gnss_b_rover_init_t){.state=GNSS_B_INIT_FAILED};s=(gnss_b_uart_baud_t){0};
  assert(gnss_b_normal_source_available(0,&init,&s) && gnss_b_normal_source_available(1,&init,&s));
  puts("B baud adapter: async DMA/ACK ownership, restore retarget, five failures and HELLO diagnostics passed");
  return 0;
}
