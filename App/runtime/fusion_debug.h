#ifndef FUSION_DEBUG_H
#define FUSION_DEBUG_H
#include <stdint.h>
#ifndef FUSION_FAULT_INJECTION_ENABLE
#define FUSION_FAULT_INJECTION_ENABLE 0
#endif
#define FUSION_DEBUG_MAGIC 0x494e5344U /* INSD */
#define FUSION_DEBUG_MAX_DURATION_MS 60000U
#define FUSION_DEBUG_MASK_A 1U
#define FUSION_DEBUG_MASK_B 2U
#define FUSION_DEBUG_MASK_HEADING 4U
/* Debug build only, SWD mailbox. Write magic/mask/duration first and seq LAST.
 * No sensor hardware is disconnected. Observation masking expires automatically.
 * A boot/reset always starts with no active mask. No actuation commands exist. */
typedef struct {
  uint32_t magic, request_mask, duration_ms, request_seq;
  uint32_t ack_seq, active_mask, expires_ms, now_ms, rejected, status;
} fusion_debug_mailbox_t;
#if FUSION_FAULT_INJECTION_ENABLE
extern volatile fusion_debug_mailbox_t g_fusion_debug;
#endif
void fusion_debug_init(void);
void fusion_debug_poll(uint32_t now);
uint32_t fusion_debug_mask(void);
#endif
