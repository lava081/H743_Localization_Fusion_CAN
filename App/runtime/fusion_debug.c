#include "fusion_debug.h"
#if FUSION_FAULT_INJECTION_ENABLE
volatile fusion_debug_mailbox_t g_fusion_debug;
static uint32_t last_seq;
void fusion_debug_init(void)
{
  g_fusion_debug=(fusion_debug_mailbox_t){0};
  last_seq=0U;
}
void fusion_debug_poll(uint32_t now)
{
  g_fusion_debug.now_ms=now;
  if(g_fusion_debug.active_mask && (int32_t)(now-g_fusion_debug.expires_ms)>=0) {
    g_fusion_debug.active_mask=0U;
    g_fusion_debug.status=3U; /* lease expired */
  }
  uint32_t seq=g_fusion_debug.request_seq;
  if(seq==last_seq)return;
  __atomic_thread_fence(__ATOMIC_ACQUIRE);
  uint32_t magic=g_fusion_debug.magic;
  uint32_t mask=g_fusion_debug.request_mask;
  uint32_t duration=g_fusion_debug.duration_ms;
  __atomic_thread_fence(__ATOMIC_ACQUIRE);
  if(seq!=g_fusion_debug.request_seq)return;
  last_seq=seq;
  if(magic!=FUSION_DEBUG_MAGIC || (mask&~7U) ||
      (mask && (!duration || duration>FUSION_DEBUG_MAX_DURATION_MS))) {
    g_fusion_debug.active_mask=0U;
    g_fusion_debug.rejected++;
    g_fusion_debug.status=magic!=FUSION_DEBUG_MAGIC?1U:2U;
  } else {
    g_fusion_debug.active_mask=mask;
    g_fusion_debug.expires_ms=now+duration;
    g_fusion_debug.status=0U;
  }
  __atomic_thread_fence(__ATOMIC_RELEASE);
  g_fusion_debug.ack_seq=seq;
}
uint32_t fusion_debug_mask(void) { return g_fusion_debug.active_mask; }
#else
void fusion_debug_init(void) {}
void fusion_debug_poll(uint32_t now) { (void)now; }
uint32_t fusion_debug_mask(void) { return 0U; }
#endif
