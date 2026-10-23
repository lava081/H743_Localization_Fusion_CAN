#ifndef WIRE_SESSION_H
#define WIRE_SESSION_H
#include "wire_schema_generated.h"
typedef struct {
  uint8_t host_nonce[16],valid;
  uint32_t request_id,counter_epoch,source_epoch,config_epoch;
  uint64_t m2_us;
} wire_probe_ledger_t;
typedef struct {
  uint8_t boot_id[16],base_boot_id[16],boot_valid,probe_seen;
  uint8_t barrier_pending,hello_completed;
  uint32_t counter_epoch;
  uint8_t last_host_nonce[16];
  uint32_t sequence[256], last_probe_ms, last_request_id;
  wire_probe_ledger_t candidate,delivered;
} wire_session_t;
void wire_session_init(wire_session_t *,const uint8_t boot_id[16],uint8_t valid);
int wire_session_rotate_counter(wire_session_t *,uint32_t epoch);
/* Called by the sole TX owner only after physical HAL completion, never when
 * merely enqueued. Old in-flight completions must be suppressed by the owner. */
void wire_session_tx_completed(wire_session_t *,uint8_t kind);
wire_v3_header_t wire_session_header(wire_session_t *,uint8_t kind,uint64_t clock_us);
/* Probe reply sequence echoes the request ID. Attempt counting stays local. */
wire_v3_header_t wire_session_reply_header(wire_session_t *,uint32_t request_id);
/* Called only after envelope validation, never in IRQ. No command types. */
int wire_session_probe(wire_session_t *,const wire_v3_frame_t *,uint32_t now_ms,uint64_t m2_us,wire_payload_probe_reply_t *);
/* Admission context is promoted only after actual successful HAL completion.
 * Exact single-use ledger; newer probes cannot rewrite an accepted core seed. */
void wire_session_probe_bind(wire_session_t *,uint32_t source_epoch,uint32_t config_epoch,uint64_t m2_us);
void wire_session_probe_delivered(wire_session_t *,uint32_t request_id,uint64_t m2_us);
int wire_session_seed_take(wire_session_t *,const wire_v3_frame_t *,const wire_payload_coarse_utc_seed_t *,
  uint64_t now_us,uint32_t source_epoch,uint32_t config_epoch,wire_probe_ledger_t *);
#endif
