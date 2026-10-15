#include "fusion_debug.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
  fusion_debug_init();assert(fusion_debug_mask()==0);
  g_fusion_debug.magic=FUSION_DEBUG_MAGIC;
  g_fusion_debug.request_mask=7;g_fusion_debug.duration_ms=5000;g_fusion_debug.request_seq=1;
  fusion_debug_poll(100);assert(fusion_debug_mask()==7 && g_fusion_debug.ack_seq==1);
  fusion_debug_poll(5099);assert(fusion_debug_mask()==7);
  fusion_debug_poll(5100);assert(fusion_debug_mask()==0 && g_fusion_debug.status==3);
  fusion_debug_poll(6000);assert(!fusion_debug_mask()); /* same seq cannot renew */
  g_fusion_debug.request_seq=2;g_fusion_debug.duration_ms=60001;
  fusion_debug_poll(6001);assert(!fusion_debug_mask() && g_fusion_debug.rejected==1);
  g_fusion_debug.request_seq=3;g_fusion_debug.duration_ms=50;
  fusion_debug_poll(UINT32_MAX-24);assert(fusion_debug_mask()==7);
  fusion_debug_poll(24);assert(fusion_debug_mask()==7);
  fusion_debug_poll(25);assert(!fusion_debug_mask());
  g_fusion_debug.request_seq=4;g_fusion_debug.request_mask=8;
  fusion_debug_poll(30);assert(!fusion_debug_mask() && g_fusion_debug.rejected==2);
  g_fusion_debug.request_seq=5;g_fusion_debug.request_mask=7;g_fusion_debug.magic=0;
  fusion_debug_poll(40);assert(!fusion_debug_mask() && g_fusion_debug.status==1);
  fusion_debug_init();assert(g_fusion_debug.request_seq==0 && !fusion_debug_mask());
  puts("debug mailbox: explicit mask, commit, expiry, wrap, invalid commands, reset passed");
}
