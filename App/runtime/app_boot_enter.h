#ifndef APP_BOOT_ENTER_H
#define APP_BOOT_ENTER_H
#include "wire_schema_generated.h"

/* Sole main-loop owner. No heap, Flash writes, polling waits or sensor/motion
 * preconditions. The platform resets only when take_reset() returns true. */
#define APP_BOOT_ENTER_TIMEOUT_MS 500U
#define APP_BOOT_ENTER_HISTORY 16U
typedef int (*app_boot_enter_send_fn)(const wire_v3_header_t *,const uint8_t *,size_t,void *);
typedef struct {
  uint8_t nonce[16],boot[16],pending,queued,reset_ready,history_used,history_next;
  uint8_t history[APP_BOOT_ENTER_HISTORY][16];
  uint32_t request_id,began_ms,accepted,rejected,timeouts;
} app_boot_enter_t;
void app_boot_enter_init(app_boot_enter_t *);
/* APP_B must return to Bootloader instead of running an unmaintainable
 * experiment when healthy boot entropy is unavailable. Never invent a nonce. */
uint8_t app_boot_enter_boot_ready(const uint8_t boot[16],uint8_t boot_valid);
/* Returns one for this command kind, including a rejected command. Envelope
 * CRC and typed required-field checks precede admission. */
int app_boot_enter_consume(app_boot_enter_t *,const wire_v3_frame_t *,
  const uint8_t boot[16],uint8_t boot_valid,uint32_t now_ms);
void app_boot_enter_service(app_boot_enter_t *,uint32_t now_ms,
  app_boot_enter_send_fn,void *);
/* Must identify the actual completed ACK, not merely its kind or enqueue.
 * Both platforms call from main after physical USART TC, never from IRQ. */
void app_boot_enter_completed(app_boot_enter_t *,const wire_v3_frame_t *,
  uint8_t ok,uint32_t now_ms);
uint8_t app_boot_enter_take_reset(app_boot_enter_t *);
#endif
