#ifndef GNSS_CORRECTION_RELAY_H
#define GNSS_CORRECTION_RELAY_H
#include <stddef.h>
#include <stdint.h>
#include "gnss_readonly_audit.h"

/* Public wire authority: protocol/h743/v3/h743.proto in yinxicar-tree-support.
 * This module is the bounded business adapter, not an alternate wire codec.
 * Sole main-loop owner; tx_complete is ISR-safe (scalar publication only).
 * send starts nonblocking UART IT and must retain bytes through completion.
 * Source 0 = H743 USART2/A (PA2/PA3, moving base and correction target);
 * source 1 = USART3/B (PB10/PB11, rover), NOT receiver UART numbers.
 * Roles follow these physical connections; receiver UIDs are diagnostic only. */
#define GNSS_RELAY_MOVING_SOURCE 0U
#define GNSS_RELAY_ROVER_SOURCE 1U
enum { GNSS_AUDIT_UNKNOWN=0, GNSS_AUDIT_WAITING=1, GNSS_AUDIT_READBACK=2,
  GNSS_AUDIT_TIMEOUT=3, GNSS_AUDIT_MALFORMED=4, GNSS_AUDIT_TX_ERROR=5 };
#define GNSS_RELAY_FRAME_BYTES 1029U
#define GNSS_RELAY_FRAGMENT_BYTES 64U
#define GNSS_RELAY_CONTROL_BYTES 40U
#define GNSS_RELAY_MON_BYTES 328U
#define GNSS_RELAY_GGA_BYTES 128U
#define GNSS_RELAY_LOCAL_TTL_US UINT64_C(1000000)
#define GNSS_RELAY_SESSION_IDLE_US UINT64_C(3000000)
#define GNSS_RELAY_PROOF_TTL_US UINT64_C(6000000)
/* Three read-only stages start inside the existing TTL. Normal request bytes
 * are 2*(8+8+36)/3 = 34.7 B/s across both ports; replies max 2*(17+336+56)/3
 * = 272.7 B/s. Timeout retries cannot start before 500ms+250ms, never loop,
 * and never extend verified_us. Shared TX ownership still waits for RTCM TC. */
#define GNSS_RELAY_RECHECK_US UINT64_C(3000000)
#define GNSS_RELAY_RETRY_US UINT64_C(250000)
#define GNSS_RELAY_RESPONSE_US UINT64_C(500000)
#define GNSS_RELAY_TX_US UINT64_C(110000)
#define GNSS_RELAY_CONTROL_TX_US UINT64_C(30000)
#define GNSS_RELAY_SOURCE_QUIET_US UINT64_C(2000000)
enum { GNSS_RELAY_TX_NONE=0, GNSS_RELAY_TX_CONFIG=1,
  GNSS_RELAY_TX_DISCOVERY=2, GNSS_RELAY_TX_RTCM=3, GNSS_RELAY_TX_OBSERVE=4 };
enum { GNSS_RELAY_IDLE=0, GNSS_RELAY_ASSEMBLING=1,
  GNSS_RELAY_QUEUED=2, GNSS_RELAY_SENDING=3, GNSS_RELAY_COMPLETE=4 };
enum { GNSS_RELAY_OK=0, GNSS_RELAY_NOT_READY=1, GNSS_RELAY_BUSY=2,
  GNSS_RELAY_SESSION=3, GNSS_RELAY_EPOCH=4, GNSS_RELAY_LENGTH=5,
  GNSS_RELAY_ORDER=6, GNSS_RELAY_EXPIRED=7, GNSS_RELAY_CRC=8,
  GNSS_RELAY_TX_ERROR=9, GNSS_RELAY_CLOCK=10, GNSS_RELAY_IDENTITY=11,
  GNSS_RELAY_DUPLICATE=12, GNSS_RELAY_TX_STALLED=13 };
typedef int (*gnss_relay_send_fn)(uint8_t source,const uint8_t *,size_t,void *);
typedef struct {
  uint8_t seen,proof_valid,stage,awaiting,receiver_uart,uid[5];
  uint8_t rtcm_input,ubx_input,ubx_output,moving_output,moving_rate;
  uint32_t source_epoch,baud,proof_sequence,rejected,timeouts;
  uint8_t last_timeout_stage;
  uint64_t last_timeout_us;
  uint64_t quiet_until_us,query_us,next_query_us,verified_us;
  /* Exact checksum-valid source payloads for offline audit; only their valid
   * lengths may be exported. MON cap = 8 + 8*40, not a receive queue. */
  uint8_t raw_unique[9],raw_mon[GNSS_RELAY_MON_BYTES],raw_cfg[48];
  uint16_t raw_unique_length,raw_mon_length,raw_cfg_length;
  /* Diagnostic RAM readbacks only; never contribute to readiness/proof TTL.
   * Valid bits are cleared before each attempt. Values/timestamps require bit. */
  uint32_t audit_values[GNSS_AUDIT_GROUPS][GNSS_AUDIT_KEYS];
  uint64_t audit_received_us[GNSS_AUDIT_GROUPS],audit_next_us,audit_query_us;
  uint32_t audit_rejected,audit_timeouts;
  uint8_t audit_group,audit_valid,audit_awaiting,audit_status[GNSS_AUDIT_GROUPS];
  uint32_t pvt_itow; uint64_t pvt_received_us;
  uint8_t pvt_seen,pvt_valid,gga_length;
  char gga[GNSS_RELAY_GGA_BYTES];
} gnss_relay_receiver_t;
typedef struct {
  uint8_t target_ready,target_source,receiver_uart,uid[5],state,reason,credit_bytes;
  uint32_t target_epoch,source_epoch,configuration_sequence;
  uint32_t frame_id,next_offset,total_length,completed_frame_id;
  /* Immutable first-fragment routing context, including after in-flight
   * target invalidation; never relabel old physical TC with current context. */
  uint32_t frame_target_epoch,frame_source_epoch;uint8_t frame_source,frame_nonce[16];
  uint32_t fragments,duplicates,rejected,crc_errors,expired,tx_started,tx_completed,tx_failed;
  uint32_t session_rejected,epoch_rejected,discovery_queries,discovery_rejected;
  uint32_t session_expired;
} gnss_relay_status_t;
/* Fixed, root-approved temporary B-only RXM-RTCM RAM observation. Not wire
 * telemetry, not navigation/time evidence. Statistics survive window close. */
#define GNSS_RTCM_OBSERVE_DELAY_US UINT64_C(180000000)
#define GNSS_RTCM_OBSERVE_WINDOW_US UINT64_C(120000000)
enum { GNSS_RTCM_OBS_DISABLED=0,GNSS_RTCM_OBS_ARMED=1,
  GNSS_RTCM_OBS_BASELINE=2,GNSS_RTCM_OBS_ENABLE=3,GNSS_RTCM_OBS_VERIFY_ON=4,GNSS_RTCM_OBS_ACTIVE=5,
  GNSS_RTCM_OBS_DISABLE=6,GNSS_RTCM_OBS_VERIFY_OFF=7,
  GNSS_RTCM_OBS_DONE=8,GNSS_RTCM_OBS_FAILED=9 };
enum { GNSS_RTCM_OBS_REASON_NONE=0,GNSS_RTCM_OBS_REASON_TIMEOUT=1,
  GNSS_RTCM_OBS_REASON_NAK=2,GNSS_RTCM_OBS_REASON_READBACK=3,
  GNSS_RTCM_OBS_REASON_TX=4,GNSS_RTCM_OBS_REASON_IDENTITY=5,
  GNSS_RTCM_OBS_REASON_CLOCK=6,GNSS_RTCM_OBS_REASON_PROOF=7 };
typedef struct {
  uint64_t first_received_us,last_received_us;
  uint32_t seen,used,not_used,unknown,station_changes;
  uint16_t msg_type,sub_type,ref_station,first_ref_station;
} gnss_rtcm_observe_slot_t;
typedef struct {
  gnss_rtcm_observe_slot_t slots[9];
  uint64_t ready_since_us,started_us,deadline_us,sent_us,finished_us,restore_until_us,
    first_received_us,last_received_us,other_first_received_us,other_last_received_us;
  uint32_t source_epoch,failures,restore_failures,crc_failed,malformed,
    counter_overflows,other_count,other_used,other_not_used,other_unknown,total_received;
  uint16_t other_msg_type,other_sub_type,other_ref_station;
  uint8_t uid[5],state,reason,awaiting,may_be_enabled,restore_attempted,baseline_verified,startup_recovered,startup_nonzero_seen,initial_value;
  uint8_t tx[17];
} gnss_rtcm_observation_t;
_Static_assert(sizeof(gnss_rtcm_observation_t)<=640U,"bounded RTCM observation RAM");
typedef struct {
  gnss_relay_receiver_t receiver[2]; gnss_relay_status_t status;
  gnss_relay_send_fn send; void *user;
  uint8_t host_nonce[16],open;
  uint8_t retired_nonce[16];uint32_t retired_target_epoch;
  uint8_t frame[GNSS_RELAY_FRAME_BYTES],control[GNSS_RELAY_CONTROL_BYTES];
  uint16_t used,total,last_offset,last_length;
  uint32_t last_frame_id,crc,last_heartbeat_id,session_target_epoch;
  uint8_t have_frame_id;
  uint64_t deadline_us,last_service_us,tx_started_us,session_progress_us;
  volatile uint8_t tx_owner,tx_source,tx_result;
  uint8_t stalled,discovery_source,epoch_exhausted,tx_audit,audit_source;
  gnss_rtcm_observation_t rtcm_observation;
} gnss_correction_relay_t;
/* One-shot arm only; no immediate I/O and cannot rearm a completed window. */
void gnss_relay_rtcm_observation_arm(gnss_correction_relay_t *);
void gnss_relay_init(gnss_correction_relay_t *,gnss_relay_send_fn,void *,
  uint64_t now_us);
/* Only call gnss_time_config_service when this is true. It may wait behind an
 * already-on-wire RTCM frame (89.323ms wire serialization @115200 before
 * possible IRQ pauses); no config TX has begun then. This is not a WCET bound.
 * Continue querying config status/expiry independently on every main loop. */
uint8_t gnss_relay_config_can_service(const gnss_correction_relay_t *);
int gnss_relay_send_config(gnss_correction_relay_t *,const uint8_t *,size_t);
/* Returns previous owner, allowing CONFIG completion to be sent to existing
 * gnss_time_config_tx_complete. A timeout NEVER releases HAL-owned buffers. */
uint8_t gnss_relay_tx_complete(gnss_correction_relay_t *,uint8_t source,uint8_t ok);
/* config_busy includes pending_action/awaiting/tx_active/recheck_due. Call
 * config first, then this; discovery and RTCM cannot race the config sender. */
void gnss_relay_service(gnss_correction_relay_t *,uint64_t now_us,uint8_t config_busy);
void gnss_relay_observe(gnss_correction_relay_t *,uint8_t source,uint8_t cls,uint8_t id,
  const uint8_t *,uint16_t,uint64_t received_us,uint8_t time_valid,uint32_t source_epoch);
int gnss_relay_open(gnss_correction_relay_t *,const uint8_t host_nonce[16],
  const uint8_t expected_uid[5],uint32_t expected_target_epoch,uint64_t now_us);
/* expected_uid remains a five-byte wire compatibility field in OPEN/keepalive.
 * Its contents do not select or authorize a route; GPIO source and epochs do. */
/* Fresh sequenced host liveness, independent of caster/RTCM production.
 * A duplicate may be ACKed but never renews the lease; IDs never wrap. */
int gnss_relay_keepalive(gnss_correction_relay_t *,const uint8_t host_nonce[16],
  const uint8_t expected_uid[5],uint32_t expected_target_epoch,uint32_t request_id,uint64_t now_us);
/* target_epoch is a route/session generation, NOT GNSS source/config epoch.
 * An actual open-session retirement advances it. UINT32_MAX exhausts it and
 * fails closed until a new MCU boot/context. New client reads STATUS first.
 * Open sessions have a 3s idle lease: only new accepted forward-fragment
 * progress, first genuine TC or a new sequenced heartbeat refreshes it.
 * Duplicate OPEN/heartbeat/fragment, GGA/status reads and invalid traffic never refresh.
 * Expiry retires the session while preserving any HAL-owned frame until TC. */
void gnss_relay_close(gnss_correction_relay_t *);
int gnss_relay_fragment(gnss_correction_relay_t *,const uint8_t host_nonce[16],
  uint32_t target_epoch,uint32_t frame_id,uint16_t offset,
  uint16_t total_length,const uint8_t *,uint8_t length,uint16_t remaining_ttl_ms,uint64_t now_us);
gnss_relay_status_t gnss_relay_status(gnss_correction_relay_t *,uint64_t now_us);
/* A receiver UTC declaration for NTRIP only, never PPS/host UTC qualification.
 * Snapshot valid only if target identity proof and original PVT remain fresh.
 * HDOP/correction age/station ID are unknown and left empty. */
int gnss_relay_gga(gnss_correction_relay_t *,uint64_t now_us,char *,size_t,
  uint32_t *itow_ms,uint64_t *received_us);
#endif
