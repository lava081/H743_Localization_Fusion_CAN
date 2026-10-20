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
static void feed_weak_secondary(void)
{
  gnss_sample_t primary=gnss[0];
  feed_fix(18,0);gnss[1]=gnss[0];gnss[0]=primary;
  gnss[1].rtk_status=1U;gnss[1].horizontal_accuracy_m=3.4F;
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
  assert(pose().position_valid && !pose().absolute_position_valid && pose().heading_valid && pose().speed_valid);
  assert(fusion_navigation_diag()->aiding_age_ms<=10000U);
  assert(fusion_navigation_diag()->aiding_level==1U);
  puts("G12 indoor 8m hAcc noise: stationary hold and low-frequency geographic aiding");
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
static void test_rtk_source_order_and_secondary_isolation(void)
{
  reset(); acquire_static();
  for(unsigned k=0;k<1500U;++k) {
    /* Secondary epochs precede the primary by 120ms and disagree by 18m. */
    if(k%100U==0U) {
      feed_weak_secondary();
    }
    if(k%100U==12U) feed_fix(0,0);
    step(0,0,0,1,1);
  }
  assert(pose().absolute_position_valid && pose().gnss_a_valid);
  assert(!fusion_navigation_diag()->static_degraded);
  assert(fusion_navigation_diag()->aiding_level==3U);
  assert(fabs(pose().local_east_m)<0.01);
  /* A better observation must also win when a weak B was accepted first. */
  reset();feed_fix(18,0);gnss[1]=gnss[0];gnss[0].state=SENSOR_OFFLINE;
  gnss[1].rtk_status=1;gnss[1].horizontal_accuracy_m=3.4F;
  step(0,0,0,1,1);
  for(unsigned k=0;k<10000U;++k) {
    if(k%100U==0U) {
      feed_weak_secondary();
    }
    if(k>=500U && k%100U==12U)feed_fix(0,0);
    step(0,0,0,1,1);
    if(k<3000U) assert(fusion_navigation_diag()->reanchors==0U);
  }
  assert(pose().absolute_position_valid && pose().gnss_a_valid);
  assert(fusion_navigation_diag()->reanchors==0U);
  assert(!fusion_navigation_diag()->static_degraded);
  /* Keep the original ENU origin; report the explicit reference relocation. */
  assert(fabs(pose().local_east_m+18.0F)<0.51);
  puts("G15 phased secondary epochs cannot degrade primary RTK; weak-first startup converges through bounded aiding without ENU reset");
}
static void test_reference_upgrade_rejects_unproven_fixes(void)
{
  for(unsigned scenario=0;scenario<3U;++scenario) {
    reset();
    for(unsigned k=0;k<600U;++k) {
      if(k%100U==0U)feed_weak_secondary();
      step(0,0,0,1,1);
    }
    assert(fusion_navigation_diag()->static_hold);
    gnss[1].state=SENSOR_TIMEOUT;
    for(unsigned k=0;k<5000U;++k) {
      if(k%100U==0U) {
        feed_fix(scenario==2U?150.0:scenario==0U?2.0*((k/100U)%2U):0.0,0);
        if(scenario==1U)gnss[0].rtk_status=1U;
      }
      step(0,0,0,1,1);
      assert(fusion_navigation_diag()->reanchors==0U);
    }
    assert(!pose().absolute_position_valid);
  }
  puts("G16 reference upgrade rejects spatially unstable, non-differential and >100m fixes after DR expiry");
}
/* Field regression: a 0.495m Float reference rejects a later 0.02m Float
 * displaced by 3.5m. Both receivers deliver phased 1Hz epochs. */
static void test_float_reference_recovery(void)
{
  for(unsigned scenario=0;scenario<3U;++scenario) {
    reset();
    for(unsigned k=0;k<400U;++k) {
      if(k%100U==0U) {feed_fix(0,0);gnss[0].rtk_status=2U;gnss[0].horizontal_accuracy_m=0.495F;}
      step(0,0,0,1,1);
    }
    assert(fusion_navigation_diag()->static_hold);
    /* A good observation at the held position must not rewrite the quality
     * of the coordinate that is still frozen at the old reference. */
    if(scenario==1U) {
      feed_fix(0,0);gnss[0].rtk_status=2U;gnss[0].horizontal_accuracy_m=0.02F;
      for(unsigned k=0;k<100U;++k)step(0,0,0,1,1);
    }
    if(scenario==2U)tick=UINT32_MAX-35000U; /* cross tick wrap via init below */
    if(scenario==2U) {
      fusion_pipeline_init();gnss[0].state=SENSOR_OFFLINE;
      for(unsigned k=0;k<400U;++k) {
        if(k%100U==0U) {feed_fix(0,0);gnss[0].rtk_status=2U;gnss[0].horizontal_accuracy_m=0.495F;}
        step(0,0,0,1,1);
      }
    }
    double last=pose().local_east_m;
    for(unsigned k=0;k<6500U;++k) {
      if(k%100U==0U || k%100U==12U) {
        unsigned id=k%100U==0U?0U:1U;
        gnss_sample_t saved=gnss[0];feed_fix(3.5,0);
        gnss[0].rtk_status=2U;gnss[0].horizontal_accuracy_m=0.02F;
        if(id) {gnss[1]=gnss[0];gnss[0]=saved;}
      }
      step(0,0,0,1,1);
      double current=pose().local_east_m;
      assert(fabs(current-last)<=0.501);last=current;
      if(k<3000U)assert(fabs(current)<0.01);
    }
    assert(pose().absolute_position_valid && pose().position_valid);
    assert(!fusion_navigation_diag()->static_degraded && !fusion_navigation_diag()->limit_exceeded);
    assert(fusion_navigation_diag()->reanchors==0U);
    assert(fabs(pose().local_east_m-3.5)<0.51);
  }
  puts("G17 Float hAcc improvement recovers with phased A/B, held quality and monotonic wrap; no position jump");
}

static void test_float_upgrade_rejects_unproven_quality(void)
{
  for(unsigned scenario=0;scenario<7U;++scenario) {
    reset();
    for(unsigned k=0;k<400U;++k) {
      if(k%100U==0U) {
        feed_fix(0,0);gnss[0].rtk_status=scenario==4U?3U:2U;
        gnss[0].horizontal_accuracy_m=scenario==6U?0.02F:0.495F;
      }
      step(0,0,0,1,1);
    }
    for(unsigned k=0;k<6000U;++k) {
      if(k%100U==0U) {
        feed_fix(scenario==3U?150.0:3.5+(scenario==2U?2.0*((k/100U)%2U):0.0),0);
        gnss[0].rtk_status=scenario==1U?1U:2U;
        gnss[0].horizontal_accuracy_m=scenario==0U?0.13F:scenario==5U?0.0F:0.02F;
      }
      step(0,0,0,1,1);
    }
    assert(!pose().absolute_position_valid && fabs(pose().local_east_m)<0.01);
    assert(fusion_navigation_diag()->reanchors==0U);
  }
  puts("G18 same-tier upgrade rejects insufficient improvement, non-differential, unstable, >100m, carrier downgrade, zero hAcc and unchanged quality");
}

static void test_claimed_fixed_secondary_cannot_revoke_healthy_float(void)
{
  reset();
  for(unsigned k=0;k<400U;++k) {
    if(k%100U==0U) {feed_fix(0,0);gnss[0].rtk_status=2U;gnss[0].horizontal_accuracy_m=0.02F;}
    step(0,0,0,1,1);
  }
  unsigned corrections=fusion_navigation_diag()->position_corrections;
  for(unsigned k=0;k<6000U;++k) {
    if(k%100U==0U) {feed_fix(0,0);gnss[0].rtk_status=2U;gnss[0].horizontal_accuracy_m=0.02F;}
    if(k%100U==12U) {
      gnss_sample_t a=gnss[0];feed_fix(3.0,0);gnss[1]=gnss[0];gnss[0]=a;
      gnss[1].rtk_status=(k/1000U)%2U?2U:3U;
    }
    step(0,0,0,1,1);
    assert(pose().position_valid && pose().absolute_position_valid && pose().gnss_a_valid);
    assert(!fusion_navigation_diag()->static_degraded && !fusion_navigation_diag()->recovery_count);
    assert(fusion_navigation_diag()->aiding_level==2U && fusion_navigation_diag()->aiding_interval_ms==1000U);
    assert(fabs(pose().local_east_m)<0.01);
  }
  assert(fusion_navigation_diag()->position_corrections>corrections+50U);
  assert(fusion_navigation_diag()->rejected_gnss>0U);
  puts("G19 secondary Float/Fixed changes cannot revoke healthy Float primary after a spatial rejection");
}

static void test_one_hz_fix_arriving_before_correction_deadline(void)
{
  reset();feed_fix(0,0);gnss[0].rtk_status=2U;step(0,0,0,1,1);
  for(unsigned k=1U;k<=6000U;++k) {
    /* First epoch is 10ms early; the latest fix remains fresh when due. */
    if(k%100U==99U) {feed_fix(0,0);gnss[0].rtk_status=2U;}
    step(0,0,0,1,1);
    assert(pose().position_valid && pose().absolute_position_valid);
  }
  assert(fusion_navigation_diag()->position_corrections==61U);
  assert(fusion_navigation_diag()->aiding_age_ms<=1010U);
  for(unsigned k=0;k<200U;++k)step(0,0,0,1,1);
  assert(fusion_navigation_diag()->position_corrections==61U);
  assert(fusion_navigation_diag()->aiding_age_ms>1500U && !pose().absolute_position_valid);
  puts("G20 1Hz receive jitter retains the latest inspected fix until the monotonic correction deadline without re-dating it");
}

int main(void)
{
  test_one_hz_fix_arriving_before_correction_deadline();
  test_claimed_fixed_secondary_cannot_revoke_healthy_float();
  test_float_upgrade_rejects_unproven_quality();
  test_float_reference_recovery();
  test_reference_upgrade_rejects_unproven_fixes();
  test_rtk_source_order_and_secondary_isolation();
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
