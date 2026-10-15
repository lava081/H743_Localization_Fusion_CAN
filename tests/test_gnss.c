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
  put32(p + 20, 100U);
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
  assert(s->baseline_mm == 1010U);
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
int main(void)
{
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
