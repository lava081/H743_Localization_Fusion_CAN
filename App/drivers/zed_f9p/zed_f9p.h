#ifndef ZED_F9P_H
#define ZED_F9P_H

#include "fusion_types.h"

/* Existing receivers deliver navigation epochs at 1 Hz. Allow one epoch plus
 * 500 ms scheduling/transport margin; invalid-fix reports revoke immediately. */
#define ZED_F9P_DATA_MAX_AGE_MS 1500U
/* 2026-10-20 user reports the displayed vehicle heading is reversed and
 * explicitly restores +180deg. Apply mounting once here so fusion, DR, ROS
 * and recording share the frame; retain raw baseline heading in diagnostics. */
#ifndef ZED_F9P_VEHICLE_HEADING_OFFSET_1E5DEG
#define ZED_F9P_VEHICLE_HEADING_OFFSET_1E5DEG 18000000L
#endif
/* User: antenna spacing lies between the 2.60m wheelbase and 4.10m body
 * length. Use a coarse +/-0.20m installation guard, not a calibrated length
 * or accuracy claim. Applies in motion and at rest, before heading caching. */
#ifndef ZED_F9P_VEHICLE_BASELINE_MIN_MM
#define ZED_F9P_VEHICLE_BASELINE_MIN_MM 2400U
#endif
#ifndef ZED_F9P_VEHICLE_BASELINE_MAX_MM
#define ZED_F9P_VEHICLE_BASELINE_MAX_MM 4300U
#endif
#if ZED_F9P_VEHICLE_BASELINE_MIN_MM > ZED_F9P_VEHICLE_BASELINE_MAX_MM
#error "Invalid vehicle antenna baseline bounds"
#endif

typedef enum { F9P_A = 0, F9P_B = 1 } f9p_id_t;
/* Public diagnostic bit assignments match h743.proto dual_gnss_reject_bits.
 * They explain admission; no bit or raw receiver flag authorizes fusion. */
enum {
 ZED_RELPOS_REJECT_VERSION=1U<<0, ZED_RELPOS_REJECT_HP=1U<<1,
 ZED_RELPOS_REJECT_BASELINE=1U<<2, ZED_RELPOS_REJECT_ACCURACY=1U<<3,
 ZED_RELPOS_REJECT_FLAGS=1U<<4, ZED_RELPOS_REJECT_REFERENCE=1U<<5,
 ZED_RELPOS_REJECT_CARRIER=1U<<6, ZED_RELPOS_REJECT_FIX_EPOCH=1U<<7,
 ZED_RELPOS_REJECT_TIMING=1U<<8, ZED_RELPOS_REJECT_ORDER=1U<<9,
 ZED_RELPOS_REJECT_STREAM=1U<<10, ZED_RELPOS_REJECT_FUSION_ACCURACY=1U<<11,
 ZED_RELPOS_REJECT_STALE=1U<<12
};
typedef struct {
  uint32_t rx_bytes, valid_ubx_frames, nav_pvt_frames, nav_status_frames;
  uint32_t nav_sat_frames, nav_relposned_frames, relpos_last_valid_count;
  uint32_t checksum_errors, length_errors, unsupported_frames, ring_overflows;
  uint32_t invalid_payloads, duplicate_epochs, out_of_order_epochs, parser_timeouts;
  uint32_t last_rx_ms, last_valid_frame_ms, last_pvt_ms, last_relposned_ms;
  uint32_t last_valid_tick_ms, timeout_events, uart_error_count, dma_restart_count;
  uint32_t h_acc_mm, v_acc_mm, rel_acc_heading_1e5deg, last_valid_baseline_mm;
  int32_t lat_e7, lon_e7, rel_n_mm, rel_e_mm, rel_d_mm, rel_heading_1e5deg;
  int32_t last_valid_n_mm, last_valid_e_mm, last_valid_d_mm;
  int32_t last_valid_rel_heading_1e5deg, last_valid_vehicle_heading_1e5deg;
  uint16_t sat_gps, sat_bds, sat_glonass, sat_galileo;
  uint32_t pps_count, pps_period_ticks, baseline_mm;
  bool online, pvt_valid, relpos_valid, heading_valid, is_moving, has_valid_relpos;
  uint8_t rtk_state, fix_type, num_sv, gnss_fix_ok, diff_soln, carr_soln;
  uint8_t rel_carr_soln, last_valid_carr;
  /* SWD diagnostic; no change to the 23-field business/wire contract. */
  uint32_t epoch_resyncs,last_valid_itow_ms;
  /* Latest checksum-valid64-byte RELPOS, including software-rejected epochs.
   * Raw negative/invalid length is represented as0 plus an explicit reason.
   * Historical last_valid_* values and existing admission rules stay separate. */
  uint32_t raw_relpos_count,raw_relpos_flags,raw_relpos_baseline_mm;
  int32_t raw_relpos_heading_1e5deg;
  uint32_t raw_relpos_accuracy_1e5deg,raw_relpos_itow_ms,raw_relpos_received_ms;
  uint32_t raw_relpos_reject_reason;
} zed_f9p_stats_t;

typedef void (*zed_f9p_ubx_observer_t)(f9p_id_t,uint8_t,uint8_t,const uint8_t *,uint16_t,uint64_t,uint8_t,uint32_t);
void zed_f9p_init(void);
void zed_f9p_set_clock(sensor_clock_fn_t clock);
/* Called after a complete checksum-valid UBX frame. 0xff/0xff with length0
 * explicitly signals a source stream discontinuity. No UART ownership change. */
void zed_f9p_set_observer(zed_f9p_ubx_observer_t observer);
void zed_f9p_poll(uint32_t now_ms);
void zed_f9p_rx_byte(f9p_id_t id, uint8_t byte, uint32_t now_ms);
/* UART discontinuities invalidate current data; historical diagnostics remain. */
void zed_f9p_reset_stream(f9p_id_t id);
const gnss_sample_t *zed_f9p_latest(f9p_id_t id);
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id);
bool zed_f9p_heading_is_fresh(f9p_id_t id, uint32_t now_ms);
void zed_f9p_inject_simulated(f9p_id_t id, const gnss_sample_t *sample);
void zed_f9p_pps_capture(uint32_t capture_ticks);

#endif
