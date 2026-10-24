#ifndef MCU_TIME_REF_H
#define MCU_TIME_REF_H
#include <stdint.h>
#define MCU_TIME_ANCHORS 8U
#define MCU_TIME_UNSYNCED 0U
#define MCU_TIME_ACQUIRING 1U
#define MCU_TIME_LOCKED 2U
#define MCU_TIME_HOLDOVER 3U
#define MCU_TIME_FAULT 4U
#define MCU_TIME_FRESH_US UINT64_C(1500000)
enum { MCU_TIME_REASON_NO_PPS=1U,MCU_TIME_REASON_NO_LABEL=2U,
  MCU_TIME_REASON_INTEGER_AMBIGUOUS=4U,MCU_TIME_REASON_SEQUENCE=8U,
  MCU_TIME_REASON_OVER_CAPTURE=16U,MCU_TIME_REASON_SOURCE_RESET=32U,
  MCU_TIME_REASON_TIME_JUMP=64U,MCU_TIME_REASON_OVERFLOW=128U,
  MCU_TIME_REASON_NO_SUPPORT=256U };
typedef struct {
  uint64_t tick_us;
  int64_t tai_ns;
} mcu_time_anchor_t;
/* External proof of exact hardware PPS phase/readback and fresh same-source
 * GNSS lock/leap/UTC support. This is not an integer seed or an error bound.
 * Only new independent observations may extend expires_tick_us. */
typedef struct {
  uint32_t counter_epoch,source_epoch,config_epoch;
  uint64_t expires_tick_us;
  int32_t tai_minus_utc_s;
  uint8_t qualified;
  int16_t leap_state;
} mcu_time_ref_support_t;
typedef struct {
  uint8_t state,pps_seen,pending,streak,integer_contract_verified;
  uint8_t tai_valid,utc_valid,uncertainty_known,rate_bound_known;
  uint8_t qerr_valid,anchors_used,utc_available;
  uint8_t support_seen,support_qualified,captures_used,seed_seen;
  uint32_t counter_epoch,reference_epoch,mapping_epoch,source_epoch,config_epoch;
  uint32_t reason_flags,pps_sequence,rate_error_ppb;
  uint64_t map_sequence,last_edge_us,pending_received_us;
  uint64_t timegps_sequence,timtp_sequence,uncertainty_ns;
  uint64_t support_expires_tick_us,seed_highwater_us;
  int64_t pending_tai_ns,anchor_tai_ns;
  uint64_t anchor_tick_us,period_us;
  int32_t tai_minus_utc_s,raw_qerr_ps;
  int16_t leap_state;
  uint64_t captures[3];
  mcu_time_anchor_t anchors[MCU_TIME_ANCHORS];
} mcu_time_ref_t;
void mcu_time_ref_init(mcu_time_ref_t *,uint32_t counter_epoch);
void mcu_time_ref_support(mcu_time_ref_t *,uint64_t now_tick_us,const mcu_time_ref_support_t *);
/* Caller binds m2 to an actually transmitted probe reply, current boot/host
 * session and single-use request ledger before calling. UTC endpoints form a
 * closed interval; both must name one second at/after UTC GPS epoch
 * (315964800 seconds). TTL is measured from m2, never
 * from a retransmission. Returns 1 if accepted pending or consumed. */
int mcu_time_ref_coarse_seed(mcu_time_ref_t *,uint64_t now_tick_us,uint64_t m2_tick_us,
  int64_t utc_lower_ns,uint64_t utc_width_ns,uint32_t counter_epoch,
  uint32_t source_epoch,uint32_t config_epoch);
void mcu_time_ref_invalidate(mcu_time_ref_t *,uint32_t reason);
int mcu_time_ref_gps_tai(int32_t week,uint32_t tow_ms,int32_t fractional_ns,int64_t *tai_ns);
/* Historical name retained for call sites: after a seed, verify absolute TAI
 * against retained hardware edges or their known next second. Arrival phase
 * never assigns a label to the next edge. Old labels do not refresh state.
 * UTC/lock qualification is controlled exclusively by external support. */
int mcu_time_ref_label_next(mcu_time_ref_t *,uint64_t received_tick_us,int64_t tai_ns,
  uint32_t source_epoch,uint64_t timegps_seq,uint64_t timtp_seq,
  int32_t tai_minus_utc_s,uint8_t utc_valid,int16_t leap_state,
  int32_t qerr_ps,uint8_t qerr_valid);
int mcu_time_ref_pps(mcu_time_ref_t *,uint64_t capture_tick_us,uint32_t sequence,uint8_t overcapture);
void mcu_time_ref_expire(mcu_time_ref_t *,uint64_t now_tick_us);
int mcu_time_ref_inverse(const mcu_time_ref_t *,int64_t tai_ns,uint64_t *tick_us);
int mcu_time_ref_evaluate(const mcu_time_ref_t *,uint64_t tick_us,int64_t *tai_ns);
#endif
