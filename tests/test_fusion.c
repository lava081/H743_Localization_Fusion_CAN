/* Host tests compile the production pipeline, output store and DR math.
 * Only sensor acquisition is mocked; no hardware device or service is touched. */
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "fusion_dr.h"
#include "fusion_debug.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
#include <assert.h>
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846
static imu_sample_t imu;
static gnss_sample_t gnss[2];
static zed_f9p_stats_t stats[2];
static wheel_sample_t can_wheels;
static WheelSpeedData wheels;
static uint32_t tick, motion_tick;
static float motion_turn;
static uint8_t have_motion;
static unsigned cases;
static uint8_t dual_current;

const imu_sample_t *yb_mra02_latest(void) { return &imu; }
const gnss_sample_t *zed_f9p_latest(f9p_id_t id) { return &gnss[id]; }
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id) { return &stats[id]; }
const wheel_sample_t *chassis_can_latest(void) { return &can_wheels; }
bool zed_f9p_heading_is_fresh(f9p_id_t id, uint32_t now)
{
  return dual_current && stats[id].relpos_last_valid_count &&
      (now - stats[id].last_valid_tick_ms) <= ZED_F9P_DATA_MAX_AGE_MS;
}

static void near(double got, double want, double tolerance)
{
  if (!isfinite(got) || fabs(got - want) > tolerance) {
    fprintf(stderr, "expected %.9f +/- %.9f, got %.9f\n", want, tolerance, got);
    assert(0);
  }
}
static FusionPose_t get(void)
{
  FusionPose_t p;
  assert(Fusion_GetPose(&p));
  return p;
}
static void reset(uint32_t now)
{
  memset(&imu, 0, sizeof(imu));
  memset(gnss, 0, sizeof(gnss));
  memset(stats, 0, sizeof(stats));
  memset(&can_wheels, 0, sizeof(can_wheels));
  memset(&wheels, 0, sizeof(wheels));
  dual_current = 0U;
  tick = now;have_motion=0U;motion_tick=now;motion_turn=0.0F;
  fusion_debug_init();
  fusion_pipeline_init();
}
static void fresh_motion(float compass_turn_deg, float speed)
{
  imu.gyro_rps[2]=(have_motion && tick!=motion_tick && (uint32_t)(tick-motion_tick)<=50U) ?
      remainderf(compass_turn_deg-motion_turn,360.0F)*(float)(PI/180.0)*1000.0F/
      ((float)(tick-motion_tick)*FUSION_GYRO_YAW_TO_COMPASS_SIGN) : 0.0F;
  motion_tick=tick;motion_turn=compass_turn_deg;have_motion=1U;
  imu.state = SENSOR_ONLINE;
  imu.raw_valid = true;
  imu.euler_valid = true;
  imu.timestamp_ms = imu.raw_timestamp_ms = imu.euler_timestamp_ms = tick;
  imu.euler_rad[2] = compass_turn_deg * (float)(PI / 180.0) * FUSION_IMU_YAW_TO_COMPASS_SIGN;
  wheels.valid = 1U;
  wheels.timeout = 0U;
  wheels.timestamp_ms = tick;
  wheels.vehicle_speed_mps = speed;
  wheels.source = WHEEL_SOURCE_CAN;
  fusion_pipeline_set_wheel_speed(&wheels);
}
static void heading(float degrees)
{
  dual_current = 1U;
  stats[1].last_valid_tick_ms = tick;
  stats[1].last_valid_vehicle_heading_1e5deg = (int32_t)lroundf(degrees * 100000.0F);
  stats[1].last_valid_carr = 2U;
  stats[1].relpos_last_valid_count++;
}
static void fix(unsigned id, double east, double north)
{
  gnss_sample_t *g = &gnss[id];
  g->state = SENSOR_ONLINE;
  g->timestamp_ms = tick;
  Fusion_Dr_EnuToWgs84(31.0, 121.0, east, north, &g->latitude_deg, &g->longitude_deg);
  g->height_m = 10.0F;
  g->horizontal_accuracy_m = 0.1F;
  g->rtk_status = 3U;
}
static void step(float turn, float speed)
{
  fusion_debug_poll(tick);
  fresh_motion(turn, speed);
  fusion_pipeline_step_100hz(tick);
}
static void start(float degrees, float speed)
{
  reset(100U);
  fix(0, 0, 0);
  heading(degrees);
  step(0, speed);
  assert(get().position_valid && get().heading_valid);
}
static void drop_gnss(void)
{
  gnss[0].state = gnss[1].state = SENSOR_TIMEOUT;
  dual_current = 0U;
}

static void test_projection_and_geodesy(void)
{
  static const float angles[] = {0, 90, 180, 270};
  static const float east[] = {0, 1, 0, -1};
  static const float north[] = {1, 0, -1, 0};
  for (unsigned i = 0; i < 4; ++i) {
    float e, n;
    double lat, lon, back_e, back_n;
    Fusion_Dr_Project(1.0F, angles[i] * (float)(PI / 180.0), &e, &n);
    near(e, east[i], 1e-6); near(n, north[i], 1e-6);
    Fusion_Dr_Project(-1.0F, angles[i] * (float)(PI / 180.0), &e, &n);
    near(e, -east[i], 1e-6); near(n, -north[i], 1e-6);
    Fusion_Dr_EnuToWgs84(31, 121, east[i] * 100, north[i] * 100, &lat, &lon);
    Fusion_Dr_Wgs84ToEnu(31, 121, lat, lon, &back_e, &back_n);
    near(back_e, east[i] * 100, 1e-6); near(back_n, north[i] * 100, 1e-6);
    cases += 3;
  }
  double lat, lon, e, n;
  Fusion_Dr_EnuToWgs84(0, 179.99999, 100, 0, &lat, &lon);
  assert(lon < 0);
  Fusion_Dr_Wgs84ToEnu(0, 179.99999, lat, lon, &e, &n);
  near(e, 100, 1e-6);
  Fusion_Dr_EnuToWgs84(90, 0, 1, 1, &lat, &lon);
  assert(isnan(lat) && isnan(lon));
  float x = 2, y = 3;
  Fusion_Dr_Integrate(&x, &y, NAN, 1, 0.01F);
  Fusion_Dr_Integrate(&x, &y, 1, 1, NAN);
  near(x, 2, 0); near(y, 3, 0);
  near(Fusion_WheelDistance_Step(5, NAN, 1), 5, 0);
  cases += 3;
}

static void test_mode_combinations(void)
{
  for (unsigned mask = 0; mask < 8; ++mask) {
    reset(100);
    if (mask & 1) fix(0, 0, 0);
    if (mask & 2) { imu.state = SENSOR_ONLINE; imu.raw_valid = imu.euler_valid = true; imu.raw_timestamp_ms = imu.euler_timestamp_ms = tick; }
    if (mask & 4) { wheels.valid = 1; wheels.timestamp_ms = tick; wheels.vehicle_speed_mps = -2; }
    fusion_pipeline_set_wheel_speed(&wheels);
    fusion_pipeline_step_100hz(tick);
    FusionPose_t p = get();
    assert(p.mode == Fusion_SelectMode(mask & 1, mask & 2, mask & 4));
    assert(p.position_valid == !!(mask & 1));
    assert(p.speed_valid == !!(mask & 4));
    assert(p.heading_valid == !!(mask & 2));
    assert(p.velocity_vector_valid == !!((mask & 2) && (mask & 4)));
    if (mask & 4) near(p.vehicle_speed_mps, -2, 0);
    cases++;
  }
}

static void test_aligned_outage_cardinals(void)
{
  static const float angles[] = {0, 90, 180, 270};
  static const float east[] = {0, 2, 0, -2};
  static const float north[] = {2, 0, -2, 0};
  for (unsigned direction = 0; direction < 4; ++direction) {
    for (unsigned reverse = 0; reverse < 2; ++reverse) {
      float sign = reverse ? -1.0F : 1.0F;
      start(angles[direction], 2 * sign);
      drop_gnss();
      for (unsigned i = 0; i < 100; ++i) { tick += 10; step(0, 2 * sign); }
      FusionPose_t p = get();
      assert(p.mode == FUSION_MODE_IMU_WHEEL);
      assert(p.position_valid && !p.absolute_position_valid && p.heading_valid);
      near(p.local_east_m, sign * east[direction], 1e-4);
      near(p.local_north_m, sign * north[direction], 1e-4);
      near(p.local_x_m, p.local_east_m, 0); near(p.local_y_m, p.local_north_m, 0);
      near(p.wheel_distance_m, 2, 1e-4);
      assert(p.fix_type == 0 && fabsf(p.position_accuracy-0.1F)<1e-6);
      assert(fusion_navigation_diag()->position_source == FUSION_POSITION_DR);
      cases++;
    }
  }
}

static void test_gnss_interpolation_and_new_sample_only(void)
{
  start(0, 1);
  for (unsigned i = 0; i < 40; ++i) { tick += 10; step(0, 1); }
  near(get().local_north_m, 0.4, 1e-5);
  assert(get().absolute_position_valid);
  fix(0, 0, 0.4);
  fusion_pipeline_step_100hz(tick);
  near(get().local_north_m, 0.4, 1e-5);
  for (unsigned i = 0; i < 10; ++i) { tick += 10; step(0, 1); }
  near(get().local_north_m, 0.5, 1e-5);
  cases++;
}

static void test_alignment_wrap_turn_and_heading_outlier(void)
{
  start(359, 1);
  drop_gnss();
  tick += 10; step(2, 1);
  near(get().yaw * 180.0 / PI, 1, 1e-4);
  /* A physical 90-degree turn is sampled over time, not a sensor reset. */
  for (unsigned k=1;k<=18;++k) {tick+=10;step(2.0F+5.0F*k,1);}
  near(get().yaw * 180.0 / PI, 91, 1e-4);
  assert(get().velocity_x > 0.99F);
  tick += 10; heading(271); step(92, 1);
  near(get().yaw * 180.0 / PI, 91, 1e-4);
  assert(fusion_navigation_diag()->rejected_heading == 1);
  tick += 10; heading(101); step(92, 1);
  double corrected = get().yaw * 180.0 / PI;
  near(corrected, 94.5, 1e-4);
  for (unsigned i = 0; i < 10; ++i) { tick += 10; step(92, 1); }
  near(get().yaw * 180.0 / PI, corrected, 1e-4);
  cases += 3;
}

static void test_long_outage_and_budget(void)
{
  start(0, 2);
  drop_gnss();
  for (unsigned i = 0; i < 3000; ++i) { tick += 10; step(0, 2); }
  near(get().local_north_m, 60, 0.005);
  assert(get().position_valid && fusion_navigation_diag()->dr_age_ms == 30000);
  tick += 10; step(0, 2);
  assert(!get().position_valid && !get().absolute_position_valid);
  assert(get().heading_valid && get().speed_valid);
  assert(fusion_navigation_diag()->limit_exceeded);
  float held = get().local_north_m;
  tick += 10; step(0, 2);
  near(get().local_north_m, held+0.02, 1e-5);
  cases++;
  start(90, 20);
  drop_gnss();
  for (unsigned i = 0; i < 1502; ++i) { tick += 10; step(0, 20); }
  assert(!get().position_valid && fusion_navigation_diag()->limit_exceeded);
  assert(fusion_navigation_diag()->dr_age_ms < FUSION_DR_MAX_AGE_MS);
  cases++;
}

static void test_recovery_rejects_outliers_and_duplicates(void)
{
  start(0, 1); drop_gnss();
  for (unsigned i = 0; i < 100; ++i) { tick += 10; step(0, 1); }
  fix(0, 1000, 1); fusion_pipeline_step_100hz(tick);
  assert(fusion_navigation_diag()->rejected_gnss == 1 && !get().absolute_position_valid);
  near(get().local_east_m, 0, 1e-6);
  for (unsigned i = 0; i < 3; ++i) {
    for (unsigned j = 0; j < 10; ++j) { tick += 10; step(0, 1); }
    fix(0, 0, (double)(tick - 100) / 1000.0); fusion_pipeline_step_100hz(tick);
    if (i < 2) {
      assert(!get().absolute_position_valid);
      assert(fusion_navigation_diag()->recovery_count == i + 1);
      fusion_pipeline_step_100hz(tick);
      assert(fusion_navigation_diag()->recovery_count == i + 1);
    }
  }
  assert(get().absolute_position_valid && get().fix_type == 3);
  near(get().local_north_m, 1.3, 1e-4);
  assert(fusion_navigation_diag()->dr_distance_m == 0);
  cases++;
}

static void test_input_and_timing_gaps(void)
{
  start(0, 1); drop_gnss();
  tick += 10; step(0, 1);
  tick += 60; step(0, 1);
  assert(!get().position_valid && get().heading_valid);
  assert(fusion_navigation_diag()->heading_alignment_source==3U);
  assert(fusion_navigation_diag()->time_gaps == 1);
  tick += 10; step(0, 1);
  assert(!get().position_valid && get().heading_valid);
  heading(0); fusion_pipeline_step_100hz(tick);
  assert(get().heading_valid && !get().position_valid);
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; wheels.valid = 0; fusion_pipeline_set_wheel_speed(&wheels);
  imu.euler_timestamp_ms = tick; fusion_pipeline_step_100hz(tick);
  assert(!get().position_valid && !get().speed_valid);
  tick += 10; step(0, 1);
  assert(!get().position_valid); /* old anchor must not silently resume */
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; imu.euler_valid = false; wheels.timestamp_ms = tick;
  fusion_pipeline_set_wheel_speed(&wheels); fusion_pipeline_step_100hz(tick);
  assert(!get().heading_valid && !get().attitude_valid && !get().position_valid);
  tick += 10; step(0, 1);
  assert(get().heading_valid && fusion_navigation_diag()->heading_alignment_source==3U);
  cases++;
}

static void test_invalid_inputs_and_slip(void)
{
  reset(100); fix(0, 0, 0); gnss[0].latitude_deg = NAN;
  fusion_pipeline_step_100hz(tick); assert(!get().position_valid);
  gnss[0].latitude_deg = 90; tick++; gnss[0].timestamp_ms = tick;
  fusion_pipeline_step_100hz(tick); assert(!get().position_valid);
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; fresh_motion(0, NAN); fusion_pipeline_step_100hz(tick);
  assert(!get().speed_valid && !get().position_valid);
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; fresh_motion(0, 1); imu.euler_rad[2] = INFINITY;
  fusion_pipeline_step_100hz(tick);
  assert(!get().heading_valid && !get().position_valid);
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; fresh_motion(0, 1); wheels.slip_suspected = 1;
  fusion_pipeline_set_wheel_speed(&wheels); fusion_pipeline_step_100hz(tick);
  assert(get().speed_valid && !get().velocity_vector_valid && !get().position_valid);
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; fresh_motion(0, 1); wheels.timestamp_ms = tick - 501;
  fusion_pipeline_set_wheel_speed(&wheels); fusion_pipeline_step_100hz(tick);
  assert(!get().speed_valid && !get().position_valid);
  cases++;
}

static void test_gnss_velocity_and_reset(void)
{
  reset(100); fix(1, 0, 0); heading(90);
  gnss[1].velocity_vector_valid = 1;
  gnss[1].velocity_east_mps = -3;
  gnss[1].velocity_north_mps = 0;
  fusion_pipeline_step_100hz(tick);
  assert(get().gnss_b_valid && !get().gnss_a_valid);
  assert(get().velocity_vector_valid && get().speed_valid);
  near(get().vehicle_speed_mps, -3, 1e-6);
  near(get().velocity_x, -3, 0);
  fusion_pipeline_init();
  assert(!get().position_valid && !get().heading_valid && !get().speed_valid);
  assert(!fusion_navigation_diag()->origin_valid);
  near(get().local_east_m, 0, 0);
  cases += 2;
}

static void test_tick_zero_and_rollover(void)
{
  reset(0); fix(0, 0, 0); heading(90); step(0, 1);
  assert(get().heading_valid && get().position_valid);
  drop_gnss(); tick = 10; step(0, 1);
  near(get().local_east_m, 0.01, 1e-6);
  cases++;
  reset(UINT32_MAX - 20U); fix(0, 0, 0); heading(90); step(0, 1);
  drop_gnss();
  for (unsigned i = 0; i < 10; ++i) { tick += 10; step(0, 1); }
  assert(get().position_valid && get().heading_valid);
  assert(fusion_navigation_diag()->time_gaps == 0);
  near(get().local_east_m, 0.1, 1e-6);
  cases++;
}

static void test_irregular_time_and_independent_freshness(void)
{
  start(0, 1); drop_gnss();
  for (unsigned i = 0; i < 100; ++i) { tick += i % 2 ? 15 : 5; step(0, 1); }
  near(get().local_north_m, 1, 1e-5);
  near(get().wheel_distance_m, 1, 1e-5);
  fusion_pipeline_step_100hz(tick);
  near(get().local_north_m, 1, 1e-5);
  cases++;
  start(0, 1); drop_gnss();
  for (unsigned i = 0; i < 11; ++i) {
    tick += 10;
    /* Raw streaming must not freshen a missing Euler packet. */
    imu.timestamp_ms = imu.raw_timestamp_ms = tick;
    imu.raw_valid = true;
    wheels.timestamp_ms = tick;
    fusion_pipeline_set_wheel_speed(&wheels);
    fusion_pipeline_step_100hz(tick);
  }
  assert(!get().heading_valid && !get().attitude_valid && !get().position_valid);
  cases++;
  start(0, 1);
  tick += 60; step(0, 1);
  assert(!fusion_navigation_diag()->heading_aligned);
  assert(!fusion_navigation_diag()->continuous);
  tick += 10; heading(0); step(0, 1);
  assert(fusion_navigation_diag()->heading_aligned);
  cases++;
  start(0, 1); drop_gnss();
  tick += 10; fresh_motion(0, 1); imu.euler_rad[2] = FLT_MAX;
  fusion_pipeline_step_100hz(tick);
  assert(!get().heading_valid && !get().attitude_valid);
  assert(isfinite(get().yaw));
  cases++;
}

static void test_far_relocation_recovery_and_receiver_fallback(void)
{
  start(0, 0); drop_gnss();
  tick += 60; step(0, 0); /* unobserved interval: prediction can no longer veto relocation */
  assert(!get().position_valid);
  for (unsigned i = 0; i < 5; ++i) {
    tick += 10; fix(0, 1000, 0); step(0, 0);
    if (i < 4) {
      assert(!get().absolute_position_valid);
      assert(fusion_navigation_diag()->recovery_count == i + 1);
      near(get().local_east_m, 0, 1e-6);
    }
  }
  assert(get().absolute_position_valid);
  assert(fusion_navigation_diag()->reanchors == 1);
  near(get().local_east_m, 1000, 0.001);
  near(fusion_navigation_diag()->origin_longitude_deg, 121, 1e-9);
  cases++;
  start(0, 0); drop_gnss();
  tick += 60; step(0, 0);
  tick += 10; fix(0, 1000, 0); step(0, 0);
  assert(!get().absolute_position_valid);
  tick += 10; fix(0, 0, 0); step(0, 0);
  assert(fusion_navigation_diag()->recovery_count == 1);
  assert(!get().absolute_position_valid && fusion_navigation_diag()->reanchors == 0);
  cases++;
  start(0, 0);
  for (unsigned i = 0; i < 3; ++i) {
    tick += 10; fix(0, 1000, 0); fix(1, 0, 0); step(0, 0);
    if (i < 2) assert(!get().absolute_position_valid);
  }
  assert(get().absolute_position_valid && get().gnss_b_valid);
  assert(fusion_navigation_diag()->rejected_gnss >= 1);
  near(get().local_east_m, 0, 1e-6);
  tick += 10; fix(0, 1000, 0); fix(1, 0, 0); step(0, 0);
  assert(get().absolute_position_valid && get().gnss_b_valid);
  cases++;
  start(0, 0); drop_gnss();
  tick += 60; step(0, 0);
  tick += 10; fix(0, 1000, 0); step(0, 0);
  assert(fusion_navigation_diag()->recovery_count == 1);
  gnss[0].state = SENSOR_TIMEOUT;
  tick += 10; fix(1, 1000, 0); step(0, 0);
  assert(fusion_navigation_diag()->recovery_count == 1);
  cases++;
}

#if FUSION_FAULT_INJECTION_ENABLE
static void inject(uint32_t mask, uint32_t duration)
{
  g_fusion_debug.magic = FUSION_DEBUG_MAGIC;
  g_fusion_debug.request_mask = mask;
  g_fusion_debug.duration_ms = duration;
  g_fusion_debug.request_seq++;
  fusion_debug_poll(tick);
  assert(g_fusion_debug.ack_seq == g_fusion_debug.request_seq);
}

static void test_debug_observation_mask_and_recovery(void)
{
  start(0, 1);
  inject(7U, 1000U);
  for (unsigned i = 0; i < 99; ++i) {
    tick += 10;
    fix(0, 0, (double)(tick - 100) / 1000.0);
    heading(0);
    gnss[0].ground_speed_valid = gnss[0].velocity_vector_valid = 1U;
    step(0, 1);
    assert(get().position_valid && !get().absolute_position_valid);
    assert(get().heading_valid && fusion_navigation_diag()->dr_active);
    /* Fusion masks snapshots; real receive diagnostics remain untouched. */
    assert(gnss[0].state == SENSOR_ONLINE && gnss[0].velocity_vector_valid);
    assert(fusion_pipeline_output()->gnss_a.state == SENSOR_OFFLINE);
    assert(!fusion_pipeline_output()->gnss_a.velocity_vector_valid);
    assert(!fusion_pipeline_output()->gnss_a.ground_speed_valid);
    uint8_t dual_valid = 1U;
    fusion_heading_diag(NULL, NULL, &dual_valid, NULL, NULL, NULL, NULL, NULL);
    assert(!dual_valid);
  }
  near(get().local_north_m, 0.99, 1e-5);
  for (unsigned i = 0; i < 3; ++i) {
    tick += 10;
    fix(0, 0, (double)(tick - 100) / 1000.0);
    heading(0);
    step(0, 1);
    assert(!fusion_debug_mask());
    if (i < 2) assert(!get().absolute_position_valid);
  }
  assert(get().absolute_position_valid && !fusion_navigation_diag()->dr_active);
  near(get().local_north_m, 1.02, 1e-5);
  cases++;

  start(0, 1);
  inject(FUSION_DEBUG_MASK_A, 1000U);
  for (unsigned k=1;k<=3;++k) {
    tick+=10;fix(1,0,0.01*k);step(0,1);
    if(k<3)assert(!get().absolute_position_valid);
  }
  assert(get().absolute_position_valid && get().gnss_b_valid && !get().gnss_a_valid);
  assert(fusion_pipeline_output()->gnss_a.state == SENSOR_OFFLINE);
  assert(fusion_pipeline_output()->gnss_b.state == SENSOR_ONLINE);
  cases++;

  start(90, 1);
  inject(FUSION_DEBUG_MASK_HEADING, 1000U);
  for (unsigned k=1;k<=4;++k) {tick+=10;step(5.0F*k,1);}
  assert(get().heading_valid && get().absolute_position_valid);
  near(get().yaw * 180.0 / PI, 110, 1e-4);
  uint8_t dual_valid = 1U;
  fusion_heading_diag(NULL, NULL, &dual_valid, NULL, NULL, NULL, NULL, NULL);
  assert(!dual_valid);
  cases++;

  reset(100);
  inject(7U, 1000U);
  fix(0, 0, 0); heading(0); step(0, 1);
  assert(!get().position_valid && !get().absolute_position_valid && get().heading_valid);
  assert(!fusion_navigation_diag()->origin_valid && !fusion_navigation_diag()->dr_active);
  cases++;

  start(0, 1);
  inject(7U, 1000U);
  tick += 10; step(0, 1);
  drop_gnss(); /* A real outage persists after removing the injected mask. */
  inject(0U, 0U);
  tick += 10; step(0, 1);
  assert(!fusion_debug_mask() && !get().absolute_position_valid && get().position_valid);
  for (unsigned i = 0; i < 3; ++i) {
    tick += 10; fix(0, 0, (double)(tick - 100) / 1000.0); step(0, 1);
    if (i < 2) assert(!get().absolute_position_valid);
  }
  assert(get().absolute_position_valid);
  cases++;
  fusion_debug_init();
}
#endif

static void test_course_alignment_without_dual(void)
{
  for(unsigned scenario=0;scenario<6;++scenario) {
    reset(100U);
    float speed=scenario==1?-4.0F:4.0F;
    for(unsigned k=0;k<=30;++k) {
      tick=100U+k*10U;
      fresh_motion(0,speed);
      imu.raw_valid=true;imu.raw_timestamp_ms=tick;imu.gyro_rps[2]=scenario==4?0.3F:0.0F;
      if(k%10==0 && !(scenario==3 && k>0)) {
        fix(0,0.04*k,0);
        gnss[0].velocity_vector_valid=1U;
        gnss[0].velocity_east_mps=scenario==5?1.0F:4.0F;
        gnss[0].velocity_accuracy_mps=scenario==2?1.0F:0.1F;
      }
      fusion_pipeline_step_100hz(tick);
    }
    if(scenario<2) {
      assert(get().heading_valid && fusion_navigation_diag()->heading_alignment_source==2U);
      near(get().yaw*180.0/PI,scenario?270.0:90.0,0.001);
      gnss[0].state=SENSOR_TIMEOUT;
      tick+=10;fresh_motion(0,speed);fusion_pipeline_step_100hz(tick);
      assert(get().position_valid && !get().absolute_position_valid);
      near(get().velocity_x,4,0.001);
    } else assert(get().heading_valid && fusion_navigation_diag()->heading_alignment_source==3U);
    cases++;
  }
}

static void test_reference_survives_missing_interval(void)
{
  start(90,1);drop_gnss();
  tick+=60;step(0,1);
  assert(get().heading_valid && !get().position_valid);
  near(get().yaw*180.0/PI,90,0.001);
  assert(fusion_navigation_diag()->heading_alignment_source==3U);
  cases++;
}
static void test_gyro_learning_rejects_bad_reference(void)
{
  for (unsigned scenario=0;scenario<5;scenario++) {
    start(180,1);
    float raw=0,truth=180;
    for (unsigned k=1;k<=1600;k++) {
      float rate=(float)((int)(((k-1U)/400U)%4U)-2)*3;
      raw+=rate*.01F;truth+=(1.08F*rate+0.3F)*.01F;
      tick+=10;
      if (k%100U==0U) {
        heading(truth);
        stats[1].last_valid_carr=scenario==0 ? 1U:2U;
        stats[1].rel_acc_heading_1e5deg=scenario==1 ? 20001U:10000U;
        stats[1].last_valid_baseline_mm=scenario==2 ? 4301U:
            (scenario==4 && (k/100U)%2U ? 3300U:3200U);
        if (scenario==3) stats[1].last_valid_tick_ms-=100U;
      }
      step(raw,1);
    }
    const fusion_gyro_calibration_t *cal=fusion_gyro_calibration_diag();
    assert(!cal->calibrated && !cal->updates && !cal->count);
    cases++;
  }
}
/* Regression: learn independent gyro rate error during good dual reception,
 * then retain corrected turns in outage despite wheel scale/direction changes. */
static void test_gyro_learning_and_wheel_independence(void)
{
  const float speeds[]={0.8F,1.2F,-0.8F,-1.2F};
  float learned_heading[4];
  for (unsigned scenario=0;scenario<4;scenario++) {
    start(180,speeds[scenario]);
    stats[1].last_valid_baseline_mm=3200U;
    stats[1].rel_acc_heading_1e5deg=10000U;
    float raw=0,truth=180;
    for (unsigned k=1;k<=24000;k++) {
      float raw_rate=(float)((int)(((k-1U)/400U)%8U)-4)*3.0F;
      raw+=raw_rate*0.01F;truth+=(1.08F*raw_rate+0.3F)*0.01F;
      tick+=10;
      if (k%100U==0U) heading(truth);
      step(raw,speeds[scenario]);
    }
    const fusion_gyro_calibration_t *cal=fusion_gyro_calibration_diag();
    assert(cal->calibrated && cal->updates>60U);
    near(cal->scale,1.08,0.001);near(cal->bias_dps,0.3,0.001);
    drop_gnss();
    float begin=get().yaw*180.0F/(float)PI;
    for (unsigned k=0;k<1000;k++) {
      tick+=10;raw+=((6.0F-0.3F)/1.08F)*0.01F;
      step(raw,speeds[scenario]);
    }
    float delta=remainderf(get().yaw*180.0F/(float)PI-begin,360);
    near(delta,60,0.03);
    assert(cal->calibrated && !cal->count && !cal->have_epoch);
    learned_heading[scenario]=get().yaw;
    tick+=60;step(raw,speeds[scenario]);
    assert(!cal->calibrated);near(cal->scale,1,0);near(cal->bias_dps,0,0);
    cases++;
  }
  for (unsigned i=1;i<4;i++) near(learned_heading[i],learned_heading[0],1e-6);
}
int main(void)
{
  test_gyro_learning_rejects_bad_reference();
  test_gyro_learning_and_wheel_independence();
  test_reference_survives_missing_interval();
  test_course_alignment_without_dual();
  test_projection_and_geodesy();
  test_mode_combinations();
  test_aligned_outage_cardinals();
  test_gnss_interpolation_and_new_sample_only();
  test_alignment_wrap_turn_and_heading_outlier();
  test_long_outage_and_budget();
  test_recovery_rejects_outliers_and_duplicates();
  test_input_and_timing_gaps();
  test_invalid_inputs_and_slip();
  test_gnss_velocity_and_reset();
  test_tick_zero_and_rollover();
  test_irregular_time_and_independent_freshness();
  test_far_relocation_recovery_and_receiver_fallback();
#if FUSION_FAULT_INJECTION_ENABLE
  test_debug_observation_mask_and_recovery();
#endif
  printf("fusion: %u scenario groups passed (IMU yaw sign %d)\n", cases, FUSION_IMU_YAW_TO_COMPASS_SIGN);
  return 0;
}
