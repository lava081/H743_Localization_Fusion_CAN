#ifndef GNSS_RELAY_WIRE_H
#define GNSS_RELAY_WIRE_H
#include "gnss_correction_relay.h"
#include "wire_session.h"
/* Canonical protocol/h743/v3/h743.proto. Main-loop, bounded adapter only.
 * send uses normal queue credit: probe remains the sole urgent producer. */
typedef int (*gnss_relay_wire_send_fn)(uint8_t,const uint8_t *,size_t,uint32_t,uint8_t,void *);
typedef struct {
  gnss_correction_relay_t *relay;wire_session_t *session;
  gnss_relay_wire_send_fn send;void *user;
  wire_payload_gnss_relay_ack_t pending_ack;
  uint8_t frame_boot[16];
  uint32_t pending_id,next_status_ms,next_gga_ms,last_ack_attempt_ms;
  uint32_t last_status_attempt_ms,last_gga_attempt_ms;
  uint32_t status_skipped,gga_skipped,status_deferred,gga_deferred;
  uint8_t status_attempted,gga_attempted,gga_revocation_pending;
  uint32_t observed_completed,observed_failed,observed_frame_id;
  uint8_t ack_pending,ack_attempted,status_source,observed_state,last_gga_valid;
} gnss_relay_wire_t;
void gnss_relay_wire_init(gnss_relay_wire_t *,gnss_correction_relay_t *,wire_session_t *,
  gnss_relay_wire_send_fn,void *,uint32_t now_ms);
/* 1 means kind belongs to this adapter, including safely rejected input. */
int gnss_relay_wire_consume(gnss_relay_wire_t *,const wire_v3_frame_t *,uint64_t now_us);
void gnss_relay_wire_service(gnss_relay_wire_t *,uint64_t now_us,uint32_t now_ms);
void gnss_relay_wire_reset(gnss_relay_wire_t *);
#endif
