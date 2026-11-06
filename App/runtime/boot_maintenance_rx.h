#ifndef BOOT_MAINTENANCE_RX_H
#define BOOT_MAINTENANCE_RX_H
#include "app_boot_enter.h"

/* USART1 fallback exclusively for BOOT_ENTER_REQ when TIM2 is unavailable.
 * DWT measures DMA/copy safety, never GNSS, UTC or measurement-time quality.
 * No second parser, DMA buffer, transmitter, heap or arbitrary UBX surface. */
#define BOOT_MAINTENANCE_RX_MAX_BATCH 64U
enum { BOOT_MAINT_RX_FIRST=1U,BOOT_MAINT_RX_DWT=2U,BOOT_MAINT_RX_CLOCK=4U,
  BOOT_MAINT_RX_GAP=8U,BOOT_MAINT_RX_CAPACITY=16U,BOOT_MAINT_RX_COPY=32U,
  BOOT_MAINT_RX_ARGUMENT=64U,BOOT_MAINT_RX_WRAP=128U,BOOT_MAINT_RX_STOPPED=256U };
typedef struct {
  uint32_t last_cycles,last_ms,last_produced,clock_hz,guard_cycles;
  uint32_t resyncs,drops,last_reason,other_frames,maintenance_frames;
  uint16_t capacity,offered;
  uint8_t anchored,copy_valid;
} boot_maintenance_rx_t;
_Static_assert(sizeof(boot_maintenance_rx_t)<=64U,"small maintenance RX state");
/* Clear the anchor when the ordinary TIM2 receive path is selected. Diagnostic
 * counters survive. resyncs changes whenever an existing parser must be reset. */
void boot_maintenance_rx_reset(boot_maintenance_rx_t *);
uint16_t boot_maintenance_rx_batch(boot_maintenance_rx_t *,uint32_t produced,
  uint32_t *consumed,uint32_t cycles_before,uint32_t cycles_after,uint32_t now_ms,
  uint32_t clock_hz,uint8_t dwt_valid,uint16_t capacity,uint16_t budget);
int boot_maintenance_rx_copy_safe(boot_maintenance_rx_t *,uint32_t produced_after,
  uint32_t copy_start,uint32_t *consumed,uint32_t cycles_before,
  uint32_t cycles_after,uint32_t now_ms,uint32_t clock_hz,uint8_t dwt_valid,
  uint16_t capacity);
/* batch/copy failures consume through produced and increment resyncs. Caller
 * resets its EXISTING wire_v3_stream_t and sets discarding=1 on that change.
 * Only private bytes from a successful copy_safe may be fed. Caller advances
 * consumed by count after processing; this module does not own the DMA ring. */
uint16_t boot_maintenance_rx_feed(boot_maintenance_rx_t *,wire_v3_stream_t *,
  app_boot_enter_t *,const uint8_t *,uint16_t count,const uint8_t boot[16],
  uint8_t boot_valid,uint32_t now_ms);
#endif
