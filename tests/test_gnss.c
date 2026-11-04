#include "zed_f9p.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define WEEK_MS 604800000U
#define REL_FLAGS 0x137U /* fix, differential, relative, fixed, moving-base, heading */

static void put32(uint8_t *p, uint32_t value)
{
  for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(value >> (8U * i));
}
static void emit(f9p_id_t id, uint8_t cls, uint8_t msg, const uint8_t *p,
                 uint16_t len, uint32_t now, bool bad_checksum)
{
  uint8_t ca = 0U, cb = 0U;
  uint8_t header[4] = {cls, msg, (uint8_t)len, (uint8_t)(len >> 8)};
  zed_f9p_rx_byte(id, 0xb5U, now);
  zed_f9p_rx_byte(id, 0x62U, now);
  for (unsigned i = 0; i < 4; i++) {
    ca += header[i]; cb += ca;
    zed_f9p_rx_byte(id, header[i], now);
  }
  for (unsigned i = 0; i < len; i++) {
    ca += p[i]; cb += ca;
    zed_f9p_rx_byte(id, p[i], now);
  }
  zed_f9p_rx_byte(id, ca, now);
  zed_f9p_rx_byte(id, bad_checksum ? (uint8_t)(cb ^ 1U) : cb, now);
}
static void pvt_payload(uint8_t p[92], uint32_t itow)
{
  memset(p, 0, 92);
  put32(p, itow);
  p[20] = 3U; p[21] = 0x83U; p[23] = 18U;
  put32(p + 24, (uint32_t)-123456789);
  put32(p + 28, 321234567);
  put32(p + 32, 123456);
  put32(p + 36, 654321);
  put32(p + 40, 100);
  put32(p + 44, 200);
  put32(p + 48, (uint32_t)-3000);
  put32(p + 52, 4000);
  put32(p + 56, (uint32_t)-500);
  put32(p + 60, 5000);
  put32(p + 64, (uint32_t)-9000000);
  put32(p + 68, 100);
}
static void rel_payload(uint8_t p[64], uint32_t itow)
{
  memset(p, 0, 64);
  p[0] = 1U;
  put32(p + 4, itow);
  put32(p + 8, 10U);
  put32(p + 12, (uint32_t)-10);
  put32(p + 16, 1U);
  put32(p + 20, 300U);
  put32(p + 24, (uint32_t)-19000000);
  p[32] = 99; p[33] = (uint8_t)-99; p[34] = (uint8_t)-99; p[35] = 99;
  put32(p + 52, 10000U);
  put32(p + 60, REL_FLAGS);
}
static void test_pvt_fields_and_timeout(void)
{
  uint8_t p[92];
  zed_f9p_init();
  pvt_payload(p, 0U);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  const gnss_sample_t *s = zed_f9p_latest(F9P_A);
  assert(s->state == SENSOR_ONLINE && s->timestamp_ms == 0U);
  assert(fabs(s->latitude_deg - 32.1234567) < 1e-8);
  assert(fabs(s->longitude_deg + 12.3456789) < 1e-8);
  assert(fabsf(s->height_m - 654.321F) < 0.001F);
  assert(fabs(s->ellipsoid_height_m - 123.456) < 1e-9);
  assert(s->source_epoch==1 && s->source_sequence==1 && s->itow_ms==0);
  assert(s->ground_speed_valid && fabsf(s->ground_speed_mps - 5.0F) < 1e-5F);
  assert(s->velocity_vector_valid && fabsf(s->velocity_north_mps + 3.0F) < 1e-5F);
  assert(fabsf(s->velocity_east_mps - 4.0F) < 1e-5F);
  assert(fabsf(s->velocity_down_mps + 0.5F) < 1e-5F);
  assert(fabsf(s->heading_deg - 270.0F) < 0.001F);
  assert(s->rtk_status == 3U);
  zed_f9p_poll(ZED_F9P_DATA_MAX_AGE_MS);
  assert(s->state == SENSOR_ONLINE);
  zed_f9p_rx_byte(F9P_A, 0x55, ZED_F9P_DATA_MAX_AGE_MS+1U); /* noise is not a heartbeat */
  zed_f9p_poll(ZED_F9P_DATA_MAX_AGE_MS+1U);
  assert(s->state == SENSOR_TIMEOUT && !s->ground_speed_valid && !s->velocity_vector_valid);
  assert(!zed_f9p_stats(F9P_A)->online && zed_f9p_stats(F9P_A)->timeout_events == 1U);
  zed_f9p_poll(ZED_F9P_DATA_MAX_AGE_MS+100U);
  assert(zed_f9p_stats(F9P_A)->timeout_events == 1U);
}
static void test_invalid_fix_and_status(void)
{
  uint8_t p[92], status[16] = {0};
  const uint8_t invalid_types[] = {0, 1, 2, 5, 255};
  for (unsigned k = 0; k < sizeof(invalid_types); k++) {
    zed_f9p_init(); pvt_payload(p, 100U);
    emit(F9P_A, 1, 7, p, sizeof(p), 10U, false);
    p[20] = invalid_types[k]; put32(p, 200U);
    emit(F9P_A, 1, 7, p, sizeof(p), 20U, false);
    assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR);
    assert(!zed_f9p_latest(F9P_A)->ground_speed_valid);
  }
  for (unsigned k = 0; k < 5; k++) {
    zed_f9p_init(); pvt_payload(p, 100U);
    emit(F9P_A, 1, 7, p, sizeof(p), 10U, false);
    put32(p, 200U);
    if (k == 0) p[21] &= (uint8_t)~1U;
    if (k == 1) p[78] = 1;
    if (k == 2) put32(p + 28, 900000001U);
    if (k == 3) put32(p + 24, (uint32_t)-1800000001L);
    if (k == 4) put32(p + 40, UINT32_MAX);
    emit(F9P_A, 1, 7, p, sizeof(p), 20U, false);
    assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR);
    assert(zed_f9p_latest(F9P_A)->rtk_status == 0U);
  }
  zed_f9p_init(); pvt_payload(p, 100U);
  put32(p + 60, (uint32_t)-123);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ONLINE);
  assert(zed_f9p_latest(F9P_A)->ground_speed_mps < 0.0F);
  assert(!zed_f9p_latest(F9P_A)->ground_speed_valid);
  assert(!zed_f9p_latest(F9P_A)->velocity_vector_valid);
  put32(status, 100U);
  emit(F9P_A, 1, 3, status, sizeof(status), 10U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR);
  pvt_payload(p, 100U);
  emit(F9P_A, 1, 7, p, sizeof(p), 11U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR); /* same epoch cannot revive */
  pvt_payload(p, 200U);
  emit(F9P_A, 1, 7, p, sizeof(p), 20U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ONLINE);
}
static void test_epoch_replay_and_wrap(void)
{
  uint8_t p[92];
  zed_f9p_init(); pvt_payload(p, 100U);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  emit(F9P_A, 1, 7, p, sizeof(p), 400U, false);
  assert(zed_f9p_latest(F9P_A)->timestamp_ms == 0U);
  assert(zed_f9p_stats(F9P_A)->duplicate_epochs == 1U);
  pvt_payload(p, 99U);
  emit(F9P_A, 1, 7, p, sizeof(p), 450U, false);
  assert(zed_f9p_stats(F9P_A)->out_of_order_epochs == 1U);
  zed_f9p_poll(ZED_F9P_DATA_MAX_AGE_MS+1U);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_TIMEOUT);
  assert(zed_f9p_stats(F9P_A)->online); /* transport alive, measurement expired */
  zed_f9p_init(); pvt_payload(p, WEEK_MS - 100U);
  emit(F9P_A, 1, 7, p, sizeof(p), UINT32_MAX - 100U, false);
  pvt_payload(p, 0U);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  assert(zed_f9p_latest(F9P_A)->timestamp_ms == 0U);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ONLINE);
  pvt_payload(p, WEEK_MS - 1U);
  emit(F9P_A, 1, 7, p, sizeof(p), 1U, false);
  assert(zed_f9p_latest(F9P_A)->timestamp_ms == 0U);
  zed_f9p_init(); pvt_payload(p, 100U);
  emit(F9P_A, 1, 7, p, sizeof(p), UINT32_MAX - 200U, false);
  zed_f9p_poll(ZED_F9P_DATA_MAX_AGE_MS-201U);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ONLINE);
  zed_f9p_poll(ZED_F9P_DATA_MAX_AGE_MS-200U);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_TIMEOUT);
  zed_f9p_init(); pvt_payload(p, 0U);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  p[21] &= (uint8_t)~1U;
  emit(F9P_A, 1, 7, p, sizeof(p), 1U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR);
}
static void test_relative_heading(void)
{
  uint8_t p[64];
  zed_f9p_init(); rel_payload(p, 100U);
  emit(F9P_B, 1, 0x3c, p, sizeof(p), 0U, false);
  const zed_f9p_stats_t *s = zed_f9p_stats(F9P_B);
  assert(zed_f9p_heading_is_fresh(F9P_B, 0U));
  assert(s->rel_n_mm == 110 && s->rel_e_mm == -110 && s->rel_d_mm == 0);
  assert(s->baseline_mm == 3010U);
  /* User-restored +180deg mounting; raw baseline remains diagnostic data. */
  assert(s->last_valid_rel_heading_1e5deg == 17000000);
  assert(s->last_valid_vehicle_heading_1e5deg == 35000000);
  assert(zed_f9p_heading_is_fresh(F9P_B, ZED_F9P_DATA_MAX_AGE_MS));
  assert(!zed_f9p_heading_is_fresh(F9P_B, ZED_F9P_DATA_MAX_AGE_MS+1U));
  emit(F9P_B, 1, 0x3c, p, sizeof(p), 400U, false);
  assert(s->last_valid_tick_ms == 0U && s->relpos_last_valid_count == 1U);
  put32(p + 4, 200U); put32(p + 60, REL_FLAGS & ~0x100U);
  emit(F9P_B, 1, 0x3c, p, sizeof(p), 401U, false);
  assert(!zed_f9p_heading_is_fresh(F9P_B, 401U));
  assert(s->last_valid_carr == 2U); /* history is never the current validity gate */
  rel_payload(p, 300U);
  emit(F9P_B, 1, 0x3c, p, sizeof(p), 402U, false);
  put32(p + 60, REL_FLAGS & ~1U);
  emit(F9P_B, 1, 0x3c, p, sizeof(p), 403U, false);
  assert(!zed_f9p_heading_is_fresh(F9P_B, 403U));
  const uint32_t bad_flags[] = {REL_FLAGS & ~1U, REL_FLAGS & ~2U,
    REL_FLAGS & ~4U, REL_FLAGS & ~0x20U, REL_FLAGS | 0x40U,
    REL_FLAGS | 0x80U, REL_FLAGS | 0x18U};
  for (unsigned k = 0; k < sizeof(bad_flags) / sizeof(bad_flags[0]); k++) {
    zed_f9p_init(); rel_payload(p, 0U); put32(p + 60, bad_flags[k]);
    emit(F9P_B, 1, 0x3c, p, sizeof(p), 0U, false);
    assert(!zed_f9p_heading_is_fresh(F9P_B, 0U));
  }
  for (unsigned k = 0; k < 5; k++) {
    zed_f9p_init(); rel_payload(p, 0U);
    if (k == 0) put32(p + 8, INT32_MAX);
    if (k == 1) put32(p + 20, (uint32_t)-1);
    if (k == 2) p[32] = 100U;
    if (k == 3) p[0] = 0U;
    if (k == 4) put32(p + 52, UINT32_MAX);
    emit(F9P_B, 1, 0x3c, p, sizeof(p), 0U, false);
    assert(!zed_f9p_heading_is_fresh(F9P_B, 0U));
    assert(zed_f9p_stats(F9P_B)->invalid_payloads == 1U);
  }
}
static void test_parser_and_large_sat(void)
{
  uint8_t p[92], sat[8 + 12 * 255] = {0};
  zed_f9p_init(); pvt_payload(p, 100U);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, true);
  assert(zed_f9p_stats(F9P_A)->checksum_errors == 1U);
  assert(zed_f9p_latest(F9P_A)->state != SENSOR_ONLINE);
  /* Damaged checksum byte can also be the first byte of the next frame. */
  const uint8_t damaged[] = {0xb5, 0x62, 0x01, 0x99, 0, 0, 0x9a, 0xb5};
  for (unsigned i = 0; i < sizeof(damaged); i++) zed_f9p_rx_byte(F9P_A, damaged[i], 1U);
  zed_f9p_rx_byte(F9P_A, 0x62, 1U);
  zed_f9p_rx_byte(F9P_A, 0x01, 1U);
  zed_f9p_rx_byte(F9P_A, 0x99, 1U);
  zed_f9p_rx_byte(F9P_A, 0, 1U); zed_f9p_rx_byte(F9P_A, 0, 1U);
  zed_f9p_rx_byte(F9P_A, 0x9a, 1U); zed_f9p_rx_byte(F9P_A, 0xcf, 1U);
  assert(zed_f9p_stats(F9P_A)->unsupported_frames == 1U);
  emit(F9P_A, 1, 7, p, sizeof(p), 2U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ONLINE);
  emit(F9P_A, 1, 7, p, 91U, 3U, false);
  assert(zed_f9p_stats(F9P_A)->length_errors == 1U);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR);
  zed_f9p_rx_byte(F9P_B, 0xb5, 0U); zed_f9p_rx_byte(F9P_B, 0x62, 0U);
  emit(F9P_B, 1, 7, p, sizeof(p), 101U, false);
  assert(zed_f9p_stats(F9P_B)->parser_timeouts == 1U);
  assert(zed_f9p_latest(F9P_B)->state == SENSOR_ONLINE);
  sat[4] = 1U; sat[5] = 255U;
  for (unsigned k = 0; k < 255U; k++) sat[8U + 12U * k] = (k % 2U) ? 3U : 0U;
  emit(F9P_B, 1, 0x35, sat, sizeof(sat), 102U, false);
  assert(zed_f9p_stats(F9P_B)->sat_gps == 128U);
  assert(zed_f9p_stats(F9P_B)->sat_bds == 127U);
  sat[5] = 254U;
  emit(F9P_B, 1, 0x35, sat, sizeof(sat), 103U, false);
  assert(zed_f9p_stats(F9P_B)->length_errors == 1U);
  assert(zed_f9p_stats(F9P_B)->sat_gps == 128U);
  zed_f9p_reset_stream(F9P_B);
  assert(zed_f9p_latest(F9P_B)->state == SENSOR_ERROR);
  assert(!zed_f9p_stats(F9P_B)->online);
  pvt_payload(p, 200U); emit(F9P_B, 1, 7, p, sizeof(p), 104U, false);
  assert(zed_f9p_latest(F9P_B)->state == SENSOR_ONLINE);
  assert(zed_f9p_latest((f9p_id_t)2) == NULL);
  assert(zed_f9p_stats((f9p_id_t)-1) == NULL);
  assert(!zed_f9p_heading_is_fresh((f9p_id_t)9, 0U));
  zed_f9p_rx_byte((f9p_id_t)2, 0, 0); zed_f9p_reset_stream((f9p_id_t)2);
  zed_f9p_inject_simulated(F9P_A, NULL);
}
static void test_pps_reset_and_random_input(void)
{
  uint8_t p[92];
  uint32_t random = 0x12345678U;
  zed_f9p_init();
  zed_f9p_pps_capture(UINT32_MAX - 10U); zed_f9p_pps_capture(9U);
  assert(zed_f9p_stats(F9P_A)->pps_period_ticks == 20U);
  zed_f9p_init(); zed_f9p_pps_capture(1000U);
  assert(zed_f9p_stats(F9P_A)->pps_count == 1U);
  assert(zed_f9p_stats(F9P_A)->pps_period_ticks == 0U);
  for (unsigned k = 0; k < 200000U; k++) {
    random = random * 1664525U + 1013904223U;
    zed_f9p_rx_byte((f9p_id_t)(k & 1U), (uint8_t)(random >> 24), k / 32U);
    if (k % 1000U == 0U) zed_f9p_poll(k / 32U);
  }
  pvt_payload(p, 1U);
  emit(F9P_A, 1, 7, p, sizeof(p), 7000U, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ONLINE);
}
static void test_one_hz_receiver_continuity(void)
{
  uint8_t p[92];
  zed_f9p_init();
  for(uint32_t now=0;now<=10000;now+=100) {
    if(now%1000U==0U) {
      pvt_payload(p,now);emit(F9P_A,1,7,p,sizeof(p),now,false);
    }
    zed_f9p_poll(now);
    assert(zed_f9p_latest(F9P_A)->state==SENSOR_ONLINE);
  }
  assert(zed_f9p_stats(F9P_A)->timeout_events==0U);
}
static void resolved_pvt(uint8_t p[92], uint32_t itow)
{
  pvt_payload(p, itow);
  p[11] = 7U; /* validDate, validTime, fullyResolved; not a local clock source */
}
static void test_epoch_reacquisition(void)
{
  const uint32_t old_times[] = {18000U, 444000U, 18000U, 439654000U};
  const uint32_t new_times[] = {439654000U, 439648000U, 86401000U, 18000U};
  uint8_t p[92], rel[64], status[16] = {0};
  for (unsigned k = 0; k < 4U; k++) {
    f9p_id_t id = (k & 1U) ? F9P_A : F9P_B;
    const zed_f9p_stats_t *s;
    zed_f9p_init();
    pvt_payload(p, old_times[k]); p[21] = 0U;
    emit(id, 1, 7, p, sizeof(p), 100U, false);
    rel_payload(rel, old_times[k]); put32(rel + 60, 1U);
    emit(id, 1, 0x3c, rel, sizeof(rel), 100U, false);
    for (unsigned i = 0; i < 3U; i++) {
      resolved_pvt(p, new_times[k] + i * 1000U);
      emit(id, 1, 7, p, sizeof(p), 2000U + i * 1000U, false);
      s = zed_f9p_stats(id);
      if (i < 2U) {
        assert(!s->pvt_valid && s->epoch_resyncs == 0U);
        assert(zed_f9p_latest(id)->timestamp_ms == 100U);
      }
    }
    assert(s->pvt_valid && s->epoch_resyncs == 1U);
    assert(zed_f9p_latest(id)->source_epoch==2 && zed_f9p_latest(id)->source_sequence==1);
    assert(zed_f9p_latest(id)->timestamp_ms == 4000U);
    assert(!zed_f9p_heading_is_fresh(id, 4000U));
    rel_payload(rel, new_times[k] + 2000U);
    emit(id, 1, 0x3c, rel, sizeof(rel), 4001U, false);
    assert(zed_f9p_heading_is_fresh(id, 4001U));
    /* Old-domain position, heading and loss-of-fix cannot poison the new one. */
    resolved_pvt(p, old_times[k] + 1000U);
    emit(id, 1, 7, p, sizeof(p), 4002U, false);
    rel_payload(rel, old_times[k] + 1000U);
    emit(id, 1, 0x3c, rel, sizeof(rel), 4002U, false);
    put32(status, old_times[k] + 1000U);
    emit(id, 1, 3, status, sizeof(status), 4002U, false);
    assert(s->pvt_valid && s->heading_valid && s->epoch_resyncs == 1U);
    assert(zed_f9p_latest(id)->timestamp_ms == 4000U);
    /* A failure in the current epoch still revokes both immediately. */
    put32(status, new_times[k] + 2000U);
    emit(id, 1, 3, status, sizeof(status), 4003U, false);
    assert(!s->pvt_valid && !s->heading_valid);
    resolved_pvt(p, new_times[k] + 2000U);
    emit(id, 1, 7, p, sizeof(p), 4004U, false);
    assert(!s->pvt_valid); /* same failed epoch cannot revive */
    resolved_pvt(p, new_times[k] + 3000U);
    emit(id, 1, 7, p, sizeof(p), 5000U, false);
    assert(s->pvt_valid);
    for (uint32_t i = 1U; i <= 5U; i++) {
      rel_payload(rel, new_times[k] + 3000U + i * 1000U);
      emit(id, 1, 0x3c, rel, sizeof(rel), 5000U + i * 1000U, false);
      zed_f9p_poll(5000U + i * 1000U);
      assert(zed_f9p_heading_is_fresh(id, 5000U + i * 1000U));
    }
    assert(!s->pvt_valid); /* fresh RELPOS is independent of missing PVT */
    put32(status, new_times[k] + 8000U);
    emit(id, 1, 3, status, sizeof(status), 10001U, false);
    assert(!s->heading_valid); /* fresh STATUS still revokes the relative epoch */
    /* Receivers resynchronize independently. */
    assert(zed_f9p_stats(id == F9P_A ? F9P_B : F9P_A)->epoch_resyncs == 0U);
  }
}
static void test_epoch_resync_rejects_unconfirmed_input(void)
{
  uint8_t p[92];
  const uint32_t base = 439654000U;
  for (unsigned mode = 0; mode < 8U; mode++) {
    zed_f9p_init(); pvt_payload(p, 18000U); p[21] = 0U;
    emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
    for (unsigned i = 0; i < 6U; i++) {
      uint32_t epoch = base + i * 1000U, now = 2000U + i * 1000U;
      if (mode == 0U) epoch = base; /* duplicate candidate cannot renew */
      if (mode == 1U) now = 2000U + i; /* buffered burst */
      if (mode == 2U) epoch = base - i * 1000U; /* reversed candidate */
      if (mode == 3U) now = 2000U + i * 2000U; /* candidate expires */
      if (mode == 7U) now = 2000U + i * 500U; /* cumulative pacing mismatch */
      resolved_pvt(p, epoch);
      if (mode == 4U) p[11] = 3U; /* unresolved time */
      if (mode == 5U) p[21] = 0U; /* no fix */
      emit(F9P_A, 1, 7, p, sizeof(p), now, mode == 6U);
      zed_f9p_poll(now);
      assert(!zed_f9p_stats(F9P_A)->pvt_valid);
      assert(zed_f9p_stats(F9P_A)->epoch_resyncs == 0U);
      assert(zed_f9p_latest(F9P_A)->timestamp_ms == 0U);
    }
  }
  /* A single outlier cannot change a fresh accepted observation. */
  zed_f9p_init(); resolved_pvt(p, 18000U);
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  resolved_pvt(p, base); emit(F9P_A, 1, 7, p, sizeof(p), 100U, false);
  assert(zed_f9p_stats(F9P_A)->pvt_valid);
  assert(zed_f9p_latest(F9P_A)->timestamp_ms == 0U);
  resolved_pvt(p, 19000U); emit(F9P_A, 1, 7, p, sizeof(p), 1000U, false);
  assert(zed_f9p_latest(F9P_A)->timestamp_ms == 1000U);
  assert(zed_f9p_stats(F9P_A)->epoch_resyncs == 0U);
  /* Invalid/unresolved input and a resumed normal domain break confirmation. */
  for (unsigned mode = 0; mode < 3U; mode++) {
    zed_f9p_init(); pvt_payload(p, 18000U); p[21] = 0U;
    emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
    for (uint32_t i = 0; i < 2U; i++) {
      resolved_pvt(p, base + i * 1000U);
      emit(F9P_A, 1, 7, p, sizeof(p), 2000U + i * 1000U, false);
    }
    resolved_pvt(p, base + 2000U);
    if (mode == 0U) p[21] = 0U;
    if (mode == 1U) p[11] = 0U;
    if (mode == 2U) put32(p, 19000U);
    emit(F9P_A, 1, 7, p, sizeof(p), 4000U, false);
    resolved_pvt(p, base + 3000U);
    emit(F9P_A, 1, 7, p, sizeof(p), 5000U, false);
    assert(zed_f9p_stats(F9P_A)->epoch_resyncs == 0U);
  }
}
static void test_epoch_resync_tick_wrap_and_stream_reset(void)
{
  uint8_t p[92];
  const uint32_t start = UINT32_MAX - 2500U, base = WEEK_MS - 1500U;
  zed_f9p_init(); pvt_payload(p, 18000U); p[21] = 0U;
  emit(F9P_A, 1, 7, p, sizeof(p), start, false);
  for (uint32_t i = 0; i < 3U; i++) {
    resolved_pvt(p, (base + 1000U * i) % WEEK_MS);
    emit(F9P_A, 1, 7, p, sizeof(p), start + 2000U + 1000U * i, false);
  }
  assert(zed_f9p_stats(F9P_A)->epoch_resyncs == 1U);
  assert(zed_f9p_stats(F9P_A)->pvt_valid);
  zed_f9p_poll(start + 5501U);
  assert(!zed_f9p_stats(F9P_A)->pvt_valid);
  /* UART recovery clears partial confirmation, not the replay history. */
  zed_f9p_init(); pvt_payload(p, 18000U); p[21] = 0U;
  emit(F9P_A, 1, 7, p, sizeof(p), 0U, false);
  for (uint32_t i = 0; i < 2U; i++) {
    resolved_pvt(p, 439654000U + 1000U * i);
    emit(F9P_A, 1, 7, p, sizeof(p), 2000U + 1000U * i, false);
  }
  zed_f9p_reset_stream(F9P_A);
  resolved_pvt(p, 439656000U);
  emit(F9P_A, 1, 7, p, sizeof(p), 4000U, false);
  assert(zed_f9p_stats(F9P_A)->epoch_resyncs == 0U);
  assert(!zed_f9p_stats(F9P_A)->pvt_valid);
}
/* Constructed UBX replay of the field failure class: an invalid delayed
 * epoch followed 145 ms later by the next valid 1 Hz epoch. The field's 1 Hz
 * report does not expose every UBX arrival, so these subsecond times are a
 * regression scenario, not claimed measurements from the receiver. */
static uint32_t tow_add(uint32_t base, uint32_t delta)
{
  return (base + delta) % WEEK_MS;
}
static void phase_recovery_seed(uint32_t base, uint32_t start)
{
  uint8_t p[92], rel[64];
  zed_f9p_init(); pvt_payload(p, 18000U); p[21] = 0U;
  emit(F9P_B, 1, 7, p, sizeof(p), start, false);
  for (uint32_t i = 0U; i < 3U; i++) {
    resolved_pvt(p, tow_add(base, i * 1000U));
    emit(F9P_B, 1, 7, p, sizeof(p), start + 2000U + i * 1000U, false);
  }
  rel_payload(rel, tow_add(base, 2000U));
  emit(F9P_B, 1, 0x3c, rel, sizeof(rel), start + 4001U, false);
  assert(zed_f9p_stats(F9P_B)->epoch_resyncs == 1U);
  assert(zed_f9p_heading_is_fresh(F9P_B, start + 4001U));
  rel_payload(rel, tow_add(base, 3000U));
  put32(rel + 20, 0U); rel[35] = 0U; put32(rel + 60, 11U);
  emit(F9P_B, 1, 0x3c, rel, sizeof(rel), start + 6000U, false);
  assert(!zed_f9p_heading_is_fresh(F9P_B, start + 6000U));
}
static void test_relpos_phase_recovery(void)
{
  uint8_t p[92], rel[64];
  for (unsigned wrap = 0U; wrap < 4U; wrap++) {
    uint32_t base = (wrap & 1U) ? WEEK_MS - 4000U : 546296000U;
    uint32_t start = (wrap & 2U) ? UINT32_MAX - 5000U : 0U;
    phase_recovery_seed(base, start);
    const zed_f9p_stats_t *s = zed_f9p_stats(F9P_B);
    resolved_pvt(p, tow_add(base, 4000U));
    emit(F9P_B, 1, 7, p, sizeof(p), start + 6001U, false);
    rel_payload(rel, tow_add(base, 4000U));
    emit(F9P_B, 1, 0x3c, rel, sizeof(rel), start + 6145U, false);
    assert(s->raw_relpos_reject_reason == 0U);
    assert(zed_f9p_heading_is_fresh(F9P_B, start + 6145U));
    assert(s->relpos_last_valid_count == 2U);
    uint64_t seq = zed_f9p_latest(F9P_B)->source_sequence;
    /* Frozen and reversed UBX cannot renew receipt/last-valid freshness. */
    for (uint32_t i = 0U; i < 4U; i++) {
      rel_payload(rel, tow_add(base, i & 1U ? 3000U : 4000U));
      emit(F9P_B, 1, 0x3c, rel, sizeof(rel), start + 7000U + i * 1000U, false);
      assert(s->relpos_last_valid_count == 2U);
      assert(s->last_valid_tick_ms == start + 6145U);
      assert(zed_f9p_latest(F9P_B)->source_sequence == seq);
    }
    assert(!zed_f9p_heading_is_fresh(F9P_B, start + 10000U));
  }
  for (unsigned mode = 0U; mode < 9U; mode++) {
    const uint32_t base = 546296000U;
    phase_recovery_seed(base, 0U);
    const zed_f9p_stats_t *s = zed_f9p_stats(F9P_B);
    resolved_pvt(p, base + 4000U);
    if (mode == 2U) p[21] = 0U; /* accepted no-fix */
    if (mode == 3U) p[11] = 3U; /* accepted unresolved time */
    if (mode == 4U) put32(p, base + 100000U); /* rejected candidate */
    if (mode == 6U) put32(p, base + 3000U); /* PVT cannot prove future epoch */
    if (mode != 1U) emit(mode == 5U ? F9P_A : F9P_B, 1, 7, p, sizeof(p),
                         6001U, mode == 7U);
    if (mode == 8U) zed_f9p_reset_stream(F9P_B);
    rel_payload(rel, base + 4000U);
    emit(F9P_B, 1, 0x3c, rel, sizeof(rel), 6145U, false);
    if (mode == 0U) assert(s->heading_valid && s->relpos_last_valid_count == 2U);
    else {
      assert(!s->heading_valid && s->relpos_last_valid_count == 1U);
      assert(s->last_valid_tick_ms == 4001U);
      assert(s->raw_relpos_reject_reason & ZED_RELPOS_REJECT_TIMING);
    }
  }
  /* Past-side proof consumes one shared age budget, not 1500 ms twice.
   * PVT and RELPOS are asynchronous; just inside the total bound works. */
  for (unsigned edge = 0U; edge < 2U; edge++) {
    const uint32_t base = 546296000U;
    phase_recovery_seed(base, 0U);
    resolved_pvt(p, base + 4000U); emit(F9P_B, 1, 7, p, sizeof(p), 6001U, false);
    resolved_pvt(p, base + 5000U); emit(F9P_B, 1, 7, p, sizeof(p), 7001U, false);
    rel_payload(rel, base + 3500U); put32(rel + 60, 11U);
    emit(F9P_B, 1, 0x3c, rel, sizeof(rel), 8000U, false);
    rel_payload(rel, base + (edge ? 4645U : 4500U));
    emit(F9P_B, 1, 0x3c, rel, sizeof(rel), 8145U, false);
    assert(zed_f9p_stats(F9P_B)->heading_valid == (edge != 0U));
    assert(zed_f9p_stats(F9P_B)->relpos_last_valid_count == (edge ? 2U : 1U));
  }
  /* PVT may precede RELPOS; its MCU extrapolation proves a new epoch ahead. */
  phase_recovery_seed(546296000U, 0U);
  resolved_pvt(p, 546300000U); emit(F9P_B, 1, 7, p, sizeof(p), 6001U, false);
  rel_payload(rel, 546299500U); put32(rel + 60, 11U);
  emit(F9P_B, 1, 0x3c, rel, sizeof(rel), 7000U, false);
  rel_payload(rel, 546300500U);
  emit(F9P_B, 1, 0x3c, rel, sizeof(rel), 7145U, false);
  assert(zed_f9p_stats(F9P_B)->heading_valid);
  /* A fresh PVT proof does not promote a real no-moving-base solution. */
  phase_recovery_seed(546296000U, 0U);
  resolved_pvt(p, 546300000U); emit(F9P_B, 1, 7, p, sizeof(p), 6001U, false);
  rel_payload(rel, 546300000U); put32(rel + 60, 11U);
  put32(rel + 20, 0U); rel[35] = 0U;
  emit(F9P_B, 1, 0x3c, rel, sizeof(rel), 6145U, false);
  assert(!zed_f9p_stats(F9P_B)->heading_valid);
  assert(zed_f9p_stats(F9P_B)->raw_relpos_reject_reason ==
         (ZED_RELPOS_REJECT_FLAGS | ZED_RELPOS_REJECT_BASELINE));
}
static void test_vehicle_baseline_guard(void)
{
  const uint32_t lengths[]={2399U,2400U,3000U,4300U,4301U,21000U};
  uint8_t p[64];
  for(unsigned i=0;i<sizeof(lengths)/sizeof(lengths[0]);++i) {
    zed_f9p_init();rel_payload(p,100U);
    put32(p+20,lengths[i]/10U);p[35]=(uint8_t)((lengths[i]%10U)*10U);
    emit(F9P_B,1,0x3c,p,sizeof(p),100U,false);
    bool expected=lengths[i]>=2400U && lengths[i]<=4300U;
    assert(zed_f9p_heading_is_fresh(F9P_B,100U)==expected);
    assert(zed_f9p_stats(F9P_B)->relpos_last_valid_count==(expected?1U:0U));
  }
  /* A new CRC-valid 21m baseline revokes current heading immediately without
   * replacing the last good 3m history, at rest or while driving. */
  zed_f9p_init();rel_payload(p,100U);put32(p+20,300U);p[35]=0;
  emit(F9P_B,1,0x3c,p,sizeof(p),100U,false);
  assert(zed_f9p_heading_is_fresh(F9P_B,100U));
  put32(p+4,200U);put32(p+20,2100U);
  emit(F9P_B,1,0x3c,p,sizeof(p),200U,false);
  assert(!zed_f9p_heading_is_fresh(F9P_B,200U));
  assert(zed_f9p_stats(F9P_B)->last_valid_baseline_mm==3000U);
  assert(zed_f9p_stats(F9P_B)->relpos_last_valid_count==1U);
}
static void test_vehicle_mounting_half_turn(void)
{
  const int32_t raw[]={0,9000000,18000000,35999999};
  const int32_t vehicle[]={18000000,27000000,0,17999999};
  for(unsigned i=0;i<4U;++i) {
    uint8_t p[64];zed_f9p_init();rel_payload(p,100U);
    put32(p+24,(uint32_t)raw[i]);emit(F9P_B,1,0x3c,p,sizeof(p),100U,false);
    const zed_f9p_stats_t *s=zed_f9p_stats(F9P_B);
    assert(zed_f9p_heading_is_fresh(F9P_B,100U));
    assert(s->rel_heading_1e5deg==raw[i] && s->last_valid_rel_heading_1e5deg==raw[i]);
    assert(s->last_valid_vehicle_heading_1e5deg==vehicle[i]);
  }
}

static void test_raw_rejected_epoch_diagnostics(void)
{
  uint8_t p[64];zed_f9p_init();rel_payload(p,1000U);
  emit(F9P_B,1,0x3c,p,64,100U,false);
  const zed_f9p_stats_t *s=zed_f9p_stats(F9P_B);
  assert(s->raw_relpos_count==1 && s->raw_relpos_reject_reason==0);
  uint32_t held=s->last_valid_baseline_mm;
  /* Field case: checksum-valid FLOAT/moving/heading flags and 2.3m length.
   * Current receiver flags survive installation rejection; good history holds. */
  put32(p+4,2000U);put32(p+20,230U);p[35]=0;
  put32(p+16,(uint32_t)-222);p[34]=0;put32(p+60,0x12fU);put32(p+52,419000U);
  emit(F9P_B,1,0x3c,p,64,1100U,false);
  assert(s->raw_relpos_count==2 && s->raw_relpos_flags==0x12fU);
  assert(s->raw_relpos_baseline_mm==2300 && s->raw_relpos_accuracy_1e5deg==419000);
  assert(s->raw_relpos_received_ms==1100 && s->raw_relpos_itow_ms==2000);
  assert(s->raw_relpos_reject_reason==ZED_RELPOS_REJECT_BASELINE);
  assert(!s->heading_valid && s->last_valid_baseline_mm==held && s->relpos_last_valid_count==1);
  emit(F9P_B,1,0x3c,p,64,1200U,true);
  assert(s->raw_relpos_count==2 && s->raw_relpos_received_ms==1100);
  emit(F9P_B,1,0x3c,p,64,1200U,false);
  assert(s->raw_relpos_reject_reason==(ZED_RELPOS_REJECT_BASELINE|ZED_RELPOS_REJECT_ORDER));
  put32(p+4,3000);p[32]=100;put32(p+60,0x1ef);
  emit(F9P_B,1,0x3c,p,64,2100,false);
  assert(s->raw_relpos_reject_reason&ZED_RELPOS_REJECT_HP);
  assert(s->raw_relpos_reject_reason&ZED_RELPOS_REJECT_REFERENCE);
  zed_f9p_reset_stream(F9P_B);
  assert(s->raw_relpos_reject_reason&ZED_RELPOS_REJECT_STREAM);
  assert(s->last_valid_baseline_mm==held);
}

int main(void)
{
  test_raw_rejected_epoch_diagnostics();
  test_vehicle_mounting_half_turn();
  test_vehicle_baseline_guard();
  test_epoch_reacquisition();
  test_relpos_phase_recovery();
  test_epoch_resync_rejects_unconfirmed_input();
  test_epoch_resync_tick_wrap_and_stream_reset();
  test_one_hz_receiver_continuity();
  test_pvt_fields_and_timeout();
  test_invalid_fix_and_status();
  test_epoch_replay_and_wrap();
  test_relative_heading();
  test_parser_and_large_sat();
  test_pps_reset_and_random_input();
  puts("GNSS production parser: all regression cases passed");
  return 0;
}
