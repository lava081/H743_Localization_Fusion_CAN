/* Long synthetic stability scenarios through the production 100 Hz pipeline. */
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "fusion_dr.h"
#include "fusion_debug.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static imu_sample_t imu;
static gnss_sample_t gnss[2];
static zed_f9p_stats_t stats[2];
static wheel_sample_t can_wheels;
static WheelSpeedData wheels;
static uint32_t tick;
const imu_sample_t *yb_mra02_latest(void) { return &imu; }
const gnss_sample_t *zed_f9p_latest(f9p_id_t id) { return &gnss[id]; }
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id) { return &stats[id]; }
const wheel_sample_t *chassis_can_latest(void) { return &can_wheels; }
bool zed_f9p_heading_is_fresh(f9p_id_t id, uint32_t now)
{ (void)id; (void)now; return false; }

static FusionPose_t pose(void)
{ FusionPose_t p; assert(Fusion_GetPose(&p)); return p; }
static void reset(void)
{
  memset(&imu, 0, sizeof(imu)); memset(gnss, 0, sizeof(gnss));
  memset(stats, 0, sizeof(stats)); memset(&wheels, 0, sizeof(wheels));
  memset(&can_wheels, 0, sizeof(can_wheels)); tick = 100U;
  fusion_debug_init(); fusion_pipeline_init();
}
static void feed_fix(double east, double north)
{
  gnss_sample_t *g = &gnss[0];
  g->state = SENSOR_ONLINE; g->timestamp_ms = tick;
  Fusion_Dr_EnuToWgs84(31.0, 121.0, east, north, &g->latitude_deg, &g->longitude_deg);
  g->height_m = 10.0F; g->horizontal_accuracy_m = 0.10F; g->rtk_status = 3U;
}
static void step(float speed, float yaw_deg, float gyro_z, uint8_t imu_good, uint8_t wheel_good)
{
  imu.state = SENSOR_ONLINE; imu.raw_valid = imu.euler_valid = imu_good != 0U;
  imu.timestamp_ms = imu.raw_timestamp_ms = imu.euler_timestamp_ms = tick;
  imu.euler_rad[2] = yaw_deg * 0.017453292519943295F * FUSION_IMU_YAW_TO_COMPASS_SIGN;
  imu.gyro_rps[2] = gyro_z;
  wheels.valid = wheel_good; wheels.timeout = 0U; wheels.timestamp_ms = tick;
  wheels.vehicle_speed_mps = speed; wheels.source = WHEEL_SOURCE_CAN;
  fusion_pipeline_set_wheel_speed(&wheels);
  fusion_debug_poll(tick); fusion_pipeline_step_100hz(tick);
  tick += 10U;
}
static void stationary_seconds(unsigned seconds, double (*position)(unsigned, unsigned), unsigned scenario)
{
  for (unsigned s=0; s<seconds; ++s) {
    for (unsigned i=0; i<100U; ++i) {
      if (i==0U) {
        double e=0.0, n=0.0;
        if (position) e=position(s,scenario);
        feed_fix(e,n);
      }
      step(0.0F,0.0F,0.0F,1U,1U);
    }
  }
}
static double random_walk(unsigned sec, unsigned scenario)
{ (void)scenario; return (double)((int)(sec%7U)-3)*0.045; }
static double slow_walk(unsigned sec, unsigned scenario)
{ (void)scenario; return (double)sec*0.0012; }
static double jump(unsigned sec, unsigned scenario)
{ (void)scenario; return sec < 10U ? 0.0 : 10.0; }
static double fixed_slow_drift(unsigned sec, unsigned scenario)
{ (void)scenario; return (double)sec*0.0015; }

static void acquire_static(void)
{
  feed_fix(0.0,0.0);
  for (unsigned i=0;i<240U;++i) {
    if (i==100U || i==200U) feed_fix(0.0,0.0);
    step(0.0F,0.0F,0.0F,1U,1U);
  }
  assert(fusion_navigation_diag()->stationary);
  assert(fusion_navigation_diag()->static_hold);
}
static void test_long_static_scenarios(void)
{
  reset(); acquire_static(); stationary_seconds(600U,random_walk,0U);
  assert(fusion_navigation_diag()->static_hold && !fusion_navigation_diag()->static_degraded);
  assert(fusion_navigation_diag()->aiding_age_ms<=FUSION_GNSS_MAX_AGE_MS);
  assert(fabs(pose().local_east_m)<0.01 && fabs(pose().local_north_m)<0.01);
  assert(fusion_navigation_diag()->dr_age_ms >= 590000U);
  reset(); acquire_static(); stationary_seconds(600U,slow_walk,0U);
  assert(fusion_navigation_diag()->static_degraded);
  assert(fabs(pose().local_east_m)<0.01 && fabs(pose().local_north_m)<0.01);
  reset(); acquire_static(); stationary_seconds(20U,jump,0U);
  assert(fusion_navigation_diag()->static_degraded && !pose().absolute_position_valid);
  reset(); acquire_static(); stationary_seconds(600U,fixed_slow_drift,0U);
  assert(fusion_navigation_diag()->static_degraded);
  puts("G01-G04 static hold: random noise held; slow and RTK-fixed drift degraded; 10m jump rejected");
}
static void test_transitions_and_invalid_sensors(void)
{
  reset(); acquire_static();
  gnss[0].velocity_vector_valid = 1U;
  gnss[0].velocity_east_mps = 5.0F;
  gnss[0].velocity_north_mps = 0.0F;
  feed_fix(0.0,0.0);
  fusion_pipeline_step_100hz(tick);
  assert(fusion_navigation_diag()->static_hold && pose().absolute_position_valid);
  assert(fusion_navigation_diag()->gnss_speed_observed && !fusion_navigation_diag()->gnss_speed_consistent);
  for (unsigned i=0;i<25U;++i) step(0.12F,0.0F,0.0F,1U,1U);
  assert(!fusion_navigation_diag()->static_hold && !fusion_navigation_diag()->stationary);
  assert(pose().local_north_m>0.015F);
  for (unsigned i=0;i<20U;++i) step(0.0F,0.0F,0.0F,1U,1U);
  for (unsigned i=0;i<220U;++i) step(0.0F,0.0F,0.0F,1U,1U);
  assert(fusion_navigation_diag()->stationary && fusion_navigation_diag()->static_hold);
  step(0.0F,0.0F,0.0F,0U,1U);
  assert(!fusion_navigation_diag()->stationary && !fusion_navigation_diag()->static_hold);
  for (unsigned i=0;i<5U;++i) step(0.0F,0.0F,0.0F,1U,0U);
  assert(!fusion_navigation_diag()->stationary);
  puts("G05-G07 motion transitions and IMU/wheel invalidation passed");
}
static void test_longitudinal_lateral_reverse_turn(void)
{
  reset(); acquire_static();
  /* Straight north prediction with a 3 cm/s cumulative cross-track drift. */
  for (unsigned s=0;s<20U;++s) {
    for (unsigned i=0;i<100U;++i) {
      if (i==0U) feed_fix((double)s*0.03,(double)s*0.10);
      step(1.0F,0.0F,0.0F,1U,1U);
    }
  }
  assert(fabs(pose().local_east_m) < 0.55F);
  reset(); acquire_static();
  for (unsigned i=0;i<150U;++i) step(-0.5F,0.0F,0.0F,1U,1U);
  assert(pose().local_north_m < -0.5F);
  for (unsigned i=0;i<150U;++i) step(0.5F,90.0F,0.2F,1U,1U);
  assert(isfinite(pose().local_east_m) && isfinite(pose().local_north_m));
  puts("G08-G10 cross-track drift, reverse, and turning trajectories passed");
}
static void test_gnss_outage_and_recovery(void)
{
  const unsigned outages[] = {5000U,10000U};
  for (unsigned c=0;c<2U;++c) {
    unsigned ms=outages[c]; reset(); feed_fix(0.0,0.0);
    for (unsigned i=0;i<3U;++i) step(1.0F,0.0F,0.0F,1U,1U);
    double start_n=pose().local_north_m;
    gnss[0].state=SENSOR_TIMEOUT;
    for (unsigned i=0;i<ms/10U;++i) step(1.0F,0.0F,0.0F,1U,1U);
    assert(pose().position_valid && !pose().absolute_position_valid);
    double expected_n=start_n+(double)ms/1000.0;
    for (unsigned i=0;i<3U;++i) {
      feed_fix(0.0,expected_n+(double)i);
      for (unsigned j=0;j<100U;++j) step(1.0F,0.0F,0.0F,1U,1U);
      if (i<2U) assert(!pose().absolute_position_valid);
    }
    assert(pose().absolute_position_valid);
  }
  puts("G11-G12 5 s / 10 s GNSS outage and three-fix recovery passed (30 s covered by regression)");
}
static void test_static_outage_recovery(void)
{
  reset();acquire_static();
  gnss[0].state=SENSOR_TIMEOUT;
  for(unsigned i=0;i<200;++i)step(0,0,0,1,1);
  assert(!pose().absolute_position_valid);
  for(unsigned sample=0;sample<3;++sample) {
    feed_fix(0,0);
    step(0,0,0,1,1);
    fprintf(stderr,"static recover %u: abs=%u count=%u hold=%u degraded=%u\n",sample,pose().absolute_position_valid,fusion_navigation_diag()->recovery_count,fusion_navigation_diag()->static_hold,fusion_navigation_diag()->static_degraded);
    if(sample<2)assert(!pose().absolute_position_valid);
  }
  assert(pose().absolute_position_valid && fusion_navigation_diag()->static_hold);
  assert(fabs(pose().local_east_m)<0.01);
  puts("G11 static GNSS loss and three-epoch recovery passed");
}
static void test_indoor_accuracy_aware_static_hold(void)
{
  reset();feed_fix(0,0);gnss[0].horizontal_accuracy_m=8.0F;
  for(unsigned k=0;k<5000;++k) {
    if(k%100U==0U) {feed_fix((k/100U)%2U?8.0:0.0,0);gnss[0].horizontal_accuracy_m=8.0F;}
    step(0,0,0,1,1);
  }
  assert(fusion_navigation_diag()->static_hold && !fusion_navigation_diag()->static_degraded);
  assert(pose().absolute_position_valid && pose().heading_valid && pose().speed_valid);
  assert(fusion_navigation_diag()->aiding_age_ms<FUSION_GNSS_MAX_AGE_MS);
  puts("G12 indoor 8m hAcc noise retains stationary aided estimate");
}
static void test_recovery_after_near_reanchor_and_input_gap(void)
{
  reset(); acquire_static();
  gnss[0].state=SENSOR_TIMEOUT;
  for(unsigned i=0;i<200U;++i) step(0,0,0,0,1);
  /* A coherent 10m correction after an unobserved interval is inside the
   * recovery innovation budget. Keep small angular motion until confirmed. */
  for(unsigned s=0;s<3U;++s) {
    feed_fix(10,0);
    for(unsigned i=0;i<100U;++i) step(0,0,0.03F,1,1);
  }
  assert(pose().absolute_position_valid);
  for(unsigned s=0;s<3U;++s) {
    feed_fix(10,0);
    for(unsigned i=0;i<100U;++i) step(0,0,0,1,1);
  }
  assert(fusion_navigation_diag()->static_hold);
  gnss[0].state=SENSOR_TIMEOUT;
  for(unsigned i=0;i<200U;++i) step(0,0,0,1,1);
  for(unsigned s=0;s<3U;++s) {
    feed_fix(10,0);
    for(unsigned i=0;i<100U;++i) step(0,0,0,1,1);
  }
  assert(pose().absolute_position_valid && !fusion_navigation_diag()->static_degraded);
  assert(fabs(pose().local_east_m-10.0F)<0.01);
  assert(fusion_navigation_diag()->aiding_age_ms<FUSION_GNSS_MAX_AGE_MS);
  puts("G13 input gap / near reanchor refreshes integrity reference; static recovery is not permanently rejected");
}
static void test_static_rejected_receiver_falls_back(void)
{
  reset(); acquire_static();
  for(unsigned s=0;s<3U;++s) {
    feed_fix(0,0); gnss[1]=gnss[0];
    feed_fix(10,0); /* Preferred A is a jump; B still agrees with held location. */
    for(unsigned i=0;i<100U;++i) step(0,0,0,1,1);
  }
  assert(pose().absolute_position_valid && pose().gnss_b_valid && !pose().gnss_a_valid);
  assert(fusion_navigation_diag()->static_hold && !fusion_navigation_diag()->static_degraded);
  assert(fabs(pose().local_east_m)<0.01);
  reset(); acquire_static();
  gnss[1]=gnss[0];
  Fusion_Dr_EnuToWgs84(31.0,121.0,10.0,0.0,&gnss[1].latitude_deg,&gnss[1].longitude_deg);
  gnss[0].state=SENSOR_TIMEOUT;
  for(unsigned s=0;s<5U;++s) {
    gnss[1].timestamp_ms=tick;
    for(unsigned i=0;i<100U;++i) step(0,0,0,1,1);
  }
  assert(!pose().absolute_position_valid && fabs(pose().local_east_m)<0.01);
  assert(fusion_navigation_diag()->rejected_gnss>=5U);
  puts("G14 a static outlier from A cannot starve coherent B recovery");
}
int main(void)
{
  test_recovery_after_near_reanchor_and_input_gap();
  test_static_rejected_receiver_falls_back();
  test_indoor_accuracy_aware_static_hold();
  test_static_outage_recovery();
  test_long_static_scenarios();
  test_transitions_and_invalid_sensors();
  test_longitudinal_lateral_reverse_turn();
  test_gnss_outage_and_recovery();
  puts("static stability synthetic algorithm behavior: PASS (not field accuracy)");
  return 0;
}
