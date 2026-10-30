#ifndef GNSS_TIME_DECODE_H
#define GNSS_TIME_DECODE_H
#include "mcu_time_ref.h"
#include "zed_f9p.h"
typedef struct {
  uint32_t source_epoch,tow_ms,pvt_tow_ms,accuracy_ns;
  int32_t week,fraction_ns,gps_minus_utc;
  int64_t gps_tai_ns,pvt_utc_ns;
  uint64_t gps_sequence,tp_sequence,gps_received_us,pvt_received_us,leap_received_us;
  uint8_t gps_valid,leap_offset_valid,pvt_utc_valid,ls_valid,ls_event_valid;
  int16_t leap_state;
  int32_t leap_event_seconds,current_ls;
  uint64_t rejected,duplicates,tp_received_us;
  uint8_t tp_payload[16],have_tp,tp_bound;
  uint64_t tp_bound_gps_sequence;
  uint64_t support_expires_us;
  int32_t support_tai_minus_utc;
  uint8_t support_valid,ls_seen;
  uint32_t ls_tow_ms;
  /* Bounded RAM diagnostics, including rejected packets; not a time witness.
   * Disposition: 0 observed,1 accepted,2 duplicate,3 backward,4 candidate,
   * 5 startup resynchronised,6 invalid iTOW. No wire protocol fields change. */
  uint64_t ls_raw_received_us,ls_candidate_received_us;
  uint32_t ls_raw_tow_ms,ls_raw_count,ls_resync_count,ls_candidate_tow_ms;
  int32_t ls_candidate_current_ls,ls_candidate_event_seconds;
  uint8_t ls_raw_version,ls_raw_valid_flags,ls_raw_current_ls,ls_raw_change;
  uint8_t ls_raw_disposition,ls_candidate_seen,ls_resync_pending,ls_reference_qualified;
} gnss_time_decode_t;
void gnss_time_decode_init(void);
void gnss_time_decode_observe(f9p_id_t,uint8_t,uint8_t,const uint8_t *,uint16_t,uint64_t,uint8_t,uint32_t);
void gnss_time_decode_bind(mcu_time_ref_t *reference);
const gnss_time_decode_t *gnss_time_decode_latest(f9p_id_t);
int gnss_time_decode_measurement(f9p_id_t,uint32_t tow_ms,uint64_t now_us,int64_t *tai_ns);
/* Last complete same-epoch UTC/lock cohort survives healthy packet ordering,
 * but explicit invalidity or its original freshness deadline revokes it. */
int gnss_time_decode_support(f9p_id_t,uint64_t now_us,mcu_time_ref_support_t *);
void gnss_time_decode_verify_label(uint64_t now_us);
#endif
