#ifndef GNSS_TIME_CONFIG_H
#define GNSS_TIME_CONFIG_H
#include <stddef.h>
#include <stdint.h>

/* One USART2 owner; send must start a nonblocking transfer and return 1 only
 * when accepted. The buffer remains owned here until tx_complete. No HAL,
 * allocation, I/O, retry loop, clock setting, or navigation-rate writes here. */
#define GNSS_CONFIG_MAX_KEYS 24U
#define GNSS_CONFIG_TX_BYTES 192U
#define GNSS_CONFIG_RESPONSE_US UINT64_C(500000)
#define GNSS_CONFIG_TX_US UINT64_C(30000)
#define GNSS_CONFIG_RECHECK_US UINT64_C(5000000)
#define GNSS_CONFIG_FRESH_US UINT64_C(6000000)
#define GNSS_CONFIG_DISCOVERY_PORTS 8U
#define GNSS_CONFIG_STREAM_QUIET_US UINT64_C(2000000)
#define GNSS_CONFIG_NOMINAL_PHASE_NS 1000000U
enum { GNSS_CONFIG_OBSERVING=0, GNSS_CONFIG_PORT_REQUIRED=1,
  GNSS_CONFIG_READING=2, GNSS_CONFIG_SETTING=3, GNSS_CONFIG_VERIFYING=4,
  GNSS_CONFIG_READY=5, GNSS_CONFIG_FAULT=6 };
enum { GNSS_CONFIG_REASON_NONE=0, GNSS_CONFIG_REASON_PORT=1,
  GNSS_CONFIG_REASON_TIMEOUT=2, GNSS_CONFIG_REASON_NAK=3,
  GNSS_CONFIG_REASON_READBACK=4, GNSS_CONFIG_REASON_STREAM=5,
  GNSS_CONFIG_REASON_RATE=6, GNSS_CONFIG_REASON_TX=7,
  GNSS_CONFIG_REASON_CLOCK=8, GNSS_CONFIG_REASON_DISCOVERY_UNSUPPORTED=9,
  GNSS_CONFIG_REASON_DISCOVERY_ERRORS=10 };
enum { GNSS_CONFIG_PORT_NONE=0,GNSS_CONFIG_PORT_EXTERNAL=1,GNSS_CONFIG_PORT_MONCOMMS=2,
  GNSS_CONFIG_PORT_GPIO_UART1=3 };
enum { GNSS_CONFIG_DISCOVERY_PENDING=0,GNSS_CONFIG_DISCOVERY_WAITING=1,
  GNSS_CONFIG_DISCOVERY_VERIFIED=2,GNSS_CONFIG_DISCOVERY_UNSUPPORTED=3,
  GNSS_CONFIG_DISCOVERY_TIMEOUT=4,GNSS_CONFIG_DISCOVERY_STREAM_RESET=5 };
enum { GNSS_CONFIG_PHASE_NO_PROOF=0,GNSS_CONFIG_PHASE_VERIFIED=1,
  GNSS_CONFIG_PHASE_CONFIG_FAULT=2,GNSS_CONFIG_PHASE_CONTEXT=3,
  GNSS_CONFIG_PHASE_STALE=4,GNSS_CONFIG_PHASE_UNSUPPORTED=5,
  GNSS_CONFIG_PHASE_MISMATCH=6,GNSS_CONFIG_PHASE_DELAY=7,
  GNSS_CONFIG_PHASE_TIMEOUT=8,GNSS_CONFIG_PHASE_NAK=9 };
/* A nominal configuration witness for integer-second disambiguation only.
 * Never a measured physical phase or a total timing-error bound. */
typedef struct {
  uint8_t valid,reason,physical_error_bound_known;
  uint32_t source_epoch,configuration_epoch,ram_readback_sequence,tp5_sequence;
  uint64_t verified_at_us,valid_until_us;
  int32_t user_delay_ns;
  int16_t antenna_delay_ns,rf_group_delay_ns;
  uint32_t nominal_delay_sum_ns,period_us,flags;
} gnss_time_config_phase_t;
typedef int (*gnss_config_send_fn)(const uint8_t *,size_t,void *);
typedef struct { uint32_t key,value,desired; uint8_t size,writable; } gnss_config_key_t;
typedef struct {
  uint8_t state,reason,receiver_uart,port_verified,tx_path_observed;
  uint8_t ram_verified,required_messages_observed,integer_contract_verified;
  uint8_t port_evidence_kind,discovery_state,mon_output_port,mon_tx_errors;
  uint32_t source_epoch,configuration_epoch,port_evidence_id;
  uint32_t tx_started,tx_rejected,tx_failed,timeouts,naks,invalid_responses;
  uint32_t rechecks,readbacks,changes,unexpected_acks;
  uint32_t discovery_queries,discovery_responses,discovery_rejected,discovery_unexpected;
  uint32_t discovery_source_epoch;
  uint32_t navigation_period_ms,additional_max_bytes_per_second;
  uint32_t delivery_max_us,delivery_evidence_id;
  uint64_t delivery_until_us,configuration_confirmed_us;
  uint64_t port_observed_us,discovery_started_us;
  uint64_t verified_at_us,last_timegps_us,last_timels_us,last_timtp_us;
  uint32_t tp5_queries,tp5_responses,tp5_rejected,tp5_timeouts,tp5_naks;
  gnss_time_config_phase_t phase;
} gnss_time_config_status_t;
typedef struct {
  gnss_time_config_status_t status;
  gnss_config_send_fn send; void *user;
  gnss_config_key_t keys[GNSS_CONFIG_MAX_KEYS];
  uint8_t key_count,awaiting,pending_action,monitor_only,have_source_epoch,restart_discovery,have_phase_snapshot;
  uint8_t tx[GNSS_CONFIG_TX_BYTES]; uint16_t tx_length;
  volatile uint8_t tx_active,tx_result;
  uint64_t sent_us,next_action_us,last_service_us;
  /* External, audited worst-case generation-to-parse delivery evidence. It is
   * NOT inferred from ACK, readback, RTT, phase consistency, or mean latency. */
  uint64_t contract_from_us,contract_until_us;
  uint32_t contract_epoch,contract_max_delivery_us,contract_evidence_id;
  uint32_t phase_keys[16],phase_pending_ram_sequence,phase_pending_configuration_epoch;
} gnss_time_config_t;
void gnss_time_config_init(gnss_time_config_t *,gnss_config_send_fn,void *,uint64_t now_us);
/* Receiver-side port, never the MCU peripheral number. A nonzero evidence ID
 * identifies an independently checked wiring/configuration record. Invalid
 * arguments fail closed; this function does not authenticate that record. */
int gnss_time_config_set_port(gnss_time_config_t *,uint8_t receiver_uart,
  uint32_t evidence_id,uint64_t now_us);
void gnss_time_config_service(gnss_time_config_t *,uint64_t now_us);
void gnss_time_config_observe(gnss_time_config_t *,uint8_t source_id,uint8_t cls,
  uint8_t msg,const uint8_t *,uint16_t len,uint64_t received_us,
  uint8_t receive_time_valid,uint32_t source_epoch);
/* ISR-safe: writes scalar flags only; service performs transitions. */
void gnss_time_config_tx_complete(gnss_time_config_t *,uint8_t ok);
/* Only call with an independently audited worst-case delivery upper bound
 * covering receiver internal generation/queues, UART, DMA and MCU servicing.
 * Bound must be strictly below one second; evidence expires within 60 seconds.
 * The label consumer MUST additionally require, for EVERY TIM-TP, that its
 * receive_tick - bound > most_recent_PPS_tick + counter_quantization_guard.
 * Otherwise even a <1s delivery bound can cross the target PPS and alias one
 * integer second. Configuration/readback alone never supplies this bound.
 * Existing hardware has no such evidence yet. No automatic caller may invent it. */
int gnss_time_config_delivery_contract(gnss_time_config_t *,uint32_t source_epoch,
  uint64_t from_us,uint64_t until_us,uint32_t max_delivery_us,
  uint32_t evidence_id,uint64_t now_us);
uint8_t gnss_time_config_integer_proof(const gnss_time_config_t *,uint64_t now_us);
gnss_time_config_status_t gnss_time_config_status(const gnss_time_config_t *,uint64_t now_us);
gnss_time_config_phase_t gnss_time_config_phase_evidence(const gnss_time_config_t *,uint64_t now_us);
#endif
