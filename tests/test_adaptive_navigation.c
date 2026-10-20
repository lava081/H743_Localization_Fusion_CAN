/* Host tests compile the production pipeline, output store and DR math.
 * Only sensor acquisition is mocked; no hardware device or service is touched. */
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "fusion_dr.h"
#include "fusion_aiding.h"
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

static void test_smooth_position_and_quality_ladder(void)
{
  start(0,1);
  tick+=1000;fix(0,0.3,1);step(0,1);
  /* An input gap is an explicit relocation, tested elsewhere. Continuous
     high-quality observations below exercise bounded corrections. */
  start(0,1);
  for (unsigned k=1;k<=100;++k) { tick+=10;step(0,1); }
  float before=get().local_east_m;
  fix(0,0.3,1);step(0,1);
  assert(get().local_east_m>before && get().local_east_m-before<=0.401F);
  assert(fusion_navigation_diag()->aiding_level==3U);
  tick+=10;fix(0,0,1);gnss[0].horizontal_accuracy_m=10.0F;gnss[0].rtk_status=1U;step(0,1);
  assert(fusion_navigation_diag()->aiding_level==1U);
  assert(fusion_navigation_diag()->aiding_interval_ms==10000U);
  unsigned corrections=fusion_navigation_diag()->position_corrections;
  for (unsigned k=0;k<500;++k) {
    tick+=10;
    if(k%100U==0U) {fix(0,0,(tick-100U)*0.001);gnss[0].horizontal_accuracy_m=10;gnss[0].rtk_status=1;}
    step(0,1);
  }
  assert(fusion_navigation_diag()->position_corrections==corrections);
  assert(!get().absolute_position_valid && get().position_valid);
  for(unsigned epoch=0;epoch<3;++epoch) {
    tick+=10;fix(0,0,(tick-100U)*0.001);step(0,1);
  }
  assert(fusion_navigation_diag()->aiding_level==1U); /* bursts do not promote */
  for(unsigned k=0;k<300;++k) {
    tick+=10;if(k%100U==0U)fix(0,0,(tick-100U)*0.001);step(0,1);
  }
  assert(fusion_navigation_diag()->aiding_level==3U);
  assert(fusion_navigation_diag()->position_corrections>corrections);
}
static void test_position_recovery_during_signed_turning_motion(void)
{
  for(unsigned scenario=0;scenario<6U;++scenario) {
    unsigned motion=scenario%3U;
    float speed=motion==1U?-1.0F:1.0F;
    reset(100U);fix(0,0,0);gnss[0].horizontal_accuracy_m=3.4F;gnss[0].rtk_status=1U;
    if(scenario>=3U) {gnss[0].horizontal_accuracy_m=0.495F;gnss[0].rtk_status=2U;}
    heading(0);step(0,speed);dual_current=0U;
    float true_e=0.0F,true_n=0.0F,last_e=0.0F,last_n=speed;
    unsigned corrected_in_motion=0U;
    for(unsigned k=1;k<=6000U;++k) {
      tick+=10;
      float turn=motion?0.01F*(float)k:0.0F;
      float ve=speed*sinf(turn*(float)(PI/180)),vn=speed*cosf(turn*(float)(PI/180));
      true_e+=0.005F*(last_e+ve);true_n+=0.005F*(last_n+vn);last_e=ve;last_n=vn;
      if(k%100U==0U || (scenario>=3U && k%100U==12U)) {
        unsigned id=k%100U==0U?0U:1U;
        fix(id,true_e+40.0F,true_n);
        if(scenario>=3U) {gnss[id].horizontal_accuracy_m=0.02F;gnss[id].rtk_status=2U;}
      }
      FusionPose_t before=get();unsigned count=fusion_navigation_diag()->position_corrections;
      step(turn,speed);
      if(fusion_navigation_diag()->position_corrections>count) {
        float de=get().local_east_m-before.local_east_m-0.005F*(speed*sinf((turn-0.01F)*(float)(PI/180))+ve);
        float dn=get().local_north_m-before.local_north_m-0.005F*(speed*cosf((turn-0.01F)*(float)(PI/180))+vn);
        assert(hypotf(de,dn)<=0.501F);corrected_in_motion++;
      }
      assert(fusion_navigation_diag()->reanchors==0U);
      assert(!fusion_navigation_diag()->stationary);
    }
    assert(corrected_in_motion>10U);
    assert(get().absolute_position_valid);
    assert(scenario>=3U || get().gnss_a_valid);
    assert(get().local_east_m-true_e>2.0F);
  }
  puts("position recovery: forward, reverse and turning motion all retain bounded correction without reference jumps");
}
static void test_stationary_heading_and_yaw_reset(void)
{
  start(90,0);dual_current=0U;
  for(unsigned k=0;k<1000;++k) { tick+=10;step(0.001F*k,0); }
  assert(fusion_navigation_diag()->stationary && fusion_navigation_diag()->static_yaw_hold);
  float heading_before=get().yaw;
  for(unsigned k=0;k<1000;++k) {tick+=10;step(1.0F+0.001F*k,0);}
  near(get().yaw,heading_before,0.0001);
  drop_gnss();tick+=10;fresh_motion(120,1);imu.gyro_rps[2]=0;fusion_pipeline_step_100hz(tick);
  assert(fusion_navigation_diag()->imu_yaw_rejects==1U);
  assert(get().position_valid && get().heading_valid);
  tick+=10;step(120,1);
  near(get().yaw,heading_before,0.0001); /* magnetic reset cannot teleport gyro heading */
  assert(get().position_valid);
  tick+=10;fresh_motion(120,1);imu.raw_timestamp_ms=tick-101U;fusion_pipeline_step_100hz(tick);
  assert(!get().position_valid && !get().imu_valid);
}
static void test_aiding_hysteresis_wrap_and_outage(void)
{
  fusion_aiding_t state={0};
  gnss_sample_t g={.timestamp_ms=UINT32_MAX-1500U,.rtk_status=1U,.horizontal_accuracy_m=10};
  fusion_aiding_observe(&state,&g,1,1);assert(state.level==1);
  g.rtk_status=3;g.horizontal_accuracy_m=.1F;g.timestamp_ms+=1000U;
  fusion_aiding_observe(&state,&g,1,0);
  for(unsigned i=0;i<500;++i)fusion_aiding_observe(&state,&g,1,0);
  assert(state.level==1 && state.promotion_count==1);
  g.timestamp_ms+=1000U;fusion_aiding_observe(&state,&g,1,0);assert(state.level==1);
  g.timestamp_ms+=1000U;fusion_aiding_observe(&state,&g,1,0);assert(state.level==3);
  g.timestamp_ms+=1000U;g.horizontal_accuracy_m=2;
  fusion_aiding_observe(&state,&g,1,0);assert(state.level==2);
  g.timestamp_ms+=1000U;g.horizontal_accuracy_m=10;
  fusion_aiding_observe(&state,&g,1,0);assert(state.level==1);
  fusion_aiding_observe(&state,&g,0,0);assert(state.level==0);
  g.timestamp_ms+=1000U;g.horizontal_accuracy_m=.1F;
  fusion_aiding_observe(&state,&g,1,0);assert(state.level==1);
}
static void test_long_outage_can_recover_accumulated_error(void)
{
  start(0,1);drop_gnss();
  for(unsigned k=0;k<3500;++k) {tick+=10;step(0,1);}
  assert(fusion_navigation_diag()->limit_exceeded && !get().position_valid);
  for(unsigned epoch=0;epoch<5;++epoch) {
    tick+=10;fix(0,5,(tick-100U)*0.001);step(0,1);
    for(unsigned j=0;j<99;++j) {tick+=10;step(0,1);}
    if(epoch>=2)assert(get().absolute_position_valid);
  }
  assert(get().local_east_m>0 && get().local_east_m<2.0F);
  assert(fusion_navigation_diag()->reanchors==0); /* correction, not teleport */
}
static void test_far_error_recovers_in_motion_without_reanchor(void)
{
  start(0,1);drop_gnss();
  for(unsigned k=0;k<3500;++k) {tick+=10;step(0,1);}
  assert(fusion_navigation_diag()->limit_exceeded);
  for(unsigned epoch=0;epoch<25;++epoch) {
    tick+=10;fix(0,150,(tick-100U)*0.001);step(0,1);
    for(unsigned j=0;j<99;++j) {tick+=10;step(0,1);}
    if(epoch>=4)assert(get().absolute_position_valid);
  }
  assert(get().local_east_m>5.0F && get().local_east_m<10.0F);
  assert(fusion_navigation_diag()->reanchors==0U);
  assert(fusion_navigation_diag()->position_corrections==22U);
}

static void test_course_correction_during_forward_and_reverse_motion(void)
{
  for(unsigned reverse=0;reverse<2;++reverse) {
    float speed=reverse?-4.0F:4.0F;
    start(0,speed);dual_current=0;
    for(unsigned k=1;k<=6000;++k) {
      tick+=10;
      if(k%100U==0U) {
        fix(0,speed*0.005*k,speed*0.008660254*k);
        gnss[0].velocity_vector_valid=1U;
        gnss[0].velocity_accuracy_mps=0.1F;
        gnss[0].velocity_east_mps=0.5F*speed;
        gnss[0].velocity_north_mps=0.8660254F*speed;
      }
      step(0,speed);
    }
    assert(fusion_navigation_diag()->heading_alignment_source==2U);
    near(get().yaw*180.0/PI,30.0,2.0);
    assert(fusion_navigation_diag()->heading_reference_valid);
  }
}

static void test_weak_aiding_cadence_and_rejection(void)
{
  start(0,1);dual_current=0;
  for(unsigned k=0;k<2200;++k) {
    tick+=10;
    if(k%100U==0U) {
      fix(0,2,(tick-100U)*0.001);gnss[0].horizontal_accuracy_m=10;gnss[0].rtk_status=1;
    }
    step(0,1);
  }
  assert(fusion_navigation_diag()->position_corrections==3U);
  assert(fusion_navigation_diag()->aiding_level==1U && get().position_valid);
  unsigned before=fusion_navigation_diag()->position_corrections;
  tick+=10;fix(0,1000,0);gnss[0].horizontal_accuracy_m=21;step(0,1);
  assert(fusion_navigation_diag()->aiding_level==0U);
  assert(fusion_navigation_diag()->position_corrections==before);
  assert(!get().absolute_position_valid);
}

static void test_heading_recovery_coherent_epochs_and_motion(void)
{
  start(0,0);dual_current=0;
  for(unsigned k=0;k<220;++k) {tick+=10;step(0,0);}
  assert(fusion_navigation_diag()->static_yaw_hold);
  for(unsigned epoch=0;epoch<5;++epoch) {
    tick+=10;heading(180);step(0,0);
    if(epoch<4) {
      near(get().yaw,0,0.001);
      assert(!fusion_navigation_diag()->heading_reference_valid);
    }
    for(unsigned k=0;k<99;++k) {tick+=10;step(0,0);}
  }
  near(get().yaw*180.0/PI,180,0.001);
  assert(fusion_navigation_diag()->heading_reference_valid);
  assert(!get().position_valid); /* spatial continuity needs new position aid */
  /* Large absolute-heading errors recover during actual turning motion.
   * IMU-compatible changes in GNSS heading must not reset the dwell. */
  start(0,1);dual_current=0;
  float last=0;
  for(unsigned k=1;k<=5000;++k) {
    tick+=10;
    float turn=0.02F*k;
    if(k%100U==0U)heading(120.0F+turn);
    step(turn,1);
    float deg=get().yaw*180.0F/(float)PI;
    float delta=fmodf(deg-last+540.0F,360.0F)-180.0F;
    assert(fabsf(delta)<=5.021F);last=deg;
    if(k<=400U)near(deg,turn,0.01);
  }
  near(get().yaw*180.0/PI,220.0,0.1);
  assert(fusion_navigation_diag()->heading_reference_valid);
  /* Incoherent absolute headings never complete moving recovery. */
  start(0,1);dual_current=0;
  for(unsigned k=1;k<=1000;++k) {
    tick+=10;if(k%100U==0U)heading((k/100U)%2U?120.0F:180.0F);step(0,1);
  }
  near(get().yaw,0,0.001);
  assert(!fusion_navigation_diag()->heading_reference_valid);
  /* Poor receiver heading accuracy cannot bootstrap an absolute reference. */
  reset(100);fix(0,0,0);heading(180);stats[1].rel_acc_heading_1e5deg=600000U;step(0,0);
  assert(fusion_navigation_diag()->heading_alignment_source==3U);
  assert(!fusion_navigation_diag()->heading_reference_valid);
  start(0,1);drop_gnss();
  for(unsigned k=0;k<3001;++k) {tick+=10;step(0,1);}
  assert(get().heading_valid && !fusion_navigation_diag()->heading_reference_valid);
  assert(fusion_navigation_diag()->heading_aid_age_ms>30000U);
}

static void test_continuous_aiding_does_not_veto_accumulated_imu_error(void)
{
  start(0,1);dual_current=0;
  for(unsigned k=1;k<=12000;++k) {
    tick+=10;
    if(k%100U==0U)fix(0,0,0.01*k);
    step(0.0002F*k,1);
  }
  assert(get().absolute_position_valid);
  assert(fusion_navigation_diag()->rejected_gnss==0U);
  assert(fabsf(get().local_east_m)<0.20F);
}

static void test_secondary_claim_does_not_revoke_moving_primary(void)
{
  for(unsigned scenario=0;scenario<3U;++scenario) {
    float speed=scenario==1U?-1.0F:1.0F;
    reset(100U);fix(0,0,0);gnss[0].horizontal_accuracy_m=0.02F;gnss[0].rtk_status=2U;
    heading(0);step(0,speed);dual_current=0U;
    float east=0,north=0,last_east=0,last_north=speed;
    for(unsigned k=1;k<=3000U;++k) {
      tick+=10;float turn=scenario==2U?0.01F*k:0;
      float ve=speed*sinf(turn*(float)(PI/180)),vn=speed*cosf(turn*(float)(PI/180));
      east+=.005F*(last_east+ve);north+=.005F*(last_north+vn);last_east=ve;last_north=vn;
      if(k%100U==0U) {fix(0,east,north);gnss[0].horizontal_accuracy_m=.02F;gnss[0].rtk_status=2U;}
      if(k%100U==12U)fix(1,east+3,north);
      step(turn,speed);
      assert(get().absolute_position_valid && get().position_valid && get().gnss_a_valid);
      assert(fusion_navigation_diag()->recovery_count==0U);
    }
    assert(fusion_navigation_diag()->rejected_gnss>0U);
  }
}

static void test_static_reference_uses_admitted_observation(void)
{
  start(0,0);
  for(unsigned k=1;k<=300U;++k) {
    tick+=10;
    if(k%100U==0U)fix(0,k<=200U?.45:.8,0);
    step(0,0);
  }
  assert(fusion_navigation_diag()->static_hold);
  assert(!fusion_navigation_diag()->static_degraded);
  assert(get().absolute_position_valid);
  /* Admitted bounded jitter is measured from the observed .45m reference,
   * not the lagging ~.16m prediction. The coordinate itself remains held. */
  assert(get().local_east_m<.3F);
  float held=get().local_east_m;
  for(unsigned k=1;k<=400U;++k) {
    tick+=10;if(k%100U==0U)fix(0,.8,0);step(0,0);
    assert(get().absolute_position_valid && !fusion_navigation_diag()->static_degraded);
    near(get().local_east_m,held,1e-6);
  }
  /* Repeated accepted noise cannot walk the fixed reference away. */
  for(unsigned k=1;k<=500U;++k) {
    tick+=10;if(k%100U==0U)fix(0,1.1,0);step(0,0);
  }
  assert(!get().absolute_position_valid && fusion_navigation_diag()->static_degraded);
}

/* The measured sd9 failure: slow creep and ~4deg/s turns while Euler yaw
 * follows magnetic disturbances, even with opposite sign. Test physical rate
 * propagation independently of the magnetic yaw, in both mounting variants. */
static void test_creep_and_disturbed_euler_turns(void)
{
  for(unsigned scenario=0;scenario<4U;++scenario) {
    float speed=(scenario&1U)?-.067F:.067F;
    float rate=(scenario&2U)?-4.0F:4.0F;
    start(350,0);
    for(unsigned k=1;k<=250U;++k){tick+=10;fix(0,0,0);step(0,0);}
    assert(fusion_navigation_diag()->static_hold);
    drop_gnss();
    for(unsigned k=1;k<=2000U;++k) {
      tick+=10;fresh_motion(0,speed);
      /* Nonzero roll/pitch; construct body gyro with the required yaw rate. */
      imu.euler_rad[0]=.115F;imu.euler_rad[1]=.088F;
      imu.gyro_rps[1]=.01F;
      imu.gyro_rps[2]=(rate*(float)(PI/180.0)/FUSION_GYRO_YAW_TO_COMPASS_SIGN*
          cosf(imu.euler_rad[1])-imu.gyro_rps[1]*sinf(imu.euler_rad[0]))/cosf(imu.euler_rad[0]);
      imu.euler_rad[2]=(-.003F*(float)k+((k%37U)==0U?1.0F:0.0F));
      fusion_pipeline_step_100hz(tick);
      float expected=350.0F+rate*.01F*(float)k;
      near(remainderf(get().yaw*(float)(180.0/PI)-expected,360),0,.04);
      assert(get().heading_valid && get().position_valid);
      if(k>12U)assert(!fusion_navigation_diag()->stationary && !fusion_navigation_diag()->static_hold);
    }
    assert(fusion_navigation_diag()->imu_yaw_rejects>0U);
    /* A fresh magnetic stream must not conceal missing or impossible rates. */
    tick+=10;fresh_motion(0,speed);imu.raw_timestamp_ms=tick-101U;
    fusion_pipeline_step_100hz(tick);assert(!get().heading_valid && !get().position_valid);
    float held=get().yaw;
    tick+=10;fresh_motion(0,speed);imu.gyro_rps[2]=NAN;
    fusion_pipeline_step_100hz(tick);assert(!get().imu_valid);near(get().yaw,held,0);
    tick+=10;fresh_motion(0,speed);imu.gyro_rps[2]=20;
    fusion_pipeline_step_100hz(tick);assert(!get().imu_valid);near(get().yaw,held,0);
    tick+=10;fresh_motion(0,speed);imu.euler_rad[1]=(float)(PI/2);
    fusion_pipeline_step_100hz(tick);assert(!get().imu_valid);near(get().yaw,held,0);
    tick+=10;fresh_motion(0,speed);imu.euler_rad[1]=0;
    fusion_pipeline_step_100hz(tick);near(get().yaw,held,0);
    assert(!fusion_navigation_diag()->continuous);
  }
}

int main(void)
{
  test_static_reference_uses_admitted_observation();
  test_creep_and_disturbed_euler_turns();
  test_secondary_claim_does_not_revoke_moving_primary();
  test_position_recovery_during_signed_turning_motion();
  test_far_error_recovers_in_motion_without_reanchor();
  test_course_correction_during_forward_and_reverse_motion();
  test_continuous_aiding_does_not_veto_accumulated_imu_error();
  test_heading_recovery_coherent_epochs_and_motion();
  test_aiding_hysteresis_wrap_and_outage();
  test_long_outage_can_recover_accumulated_error();
  test_weak_aiding_cadence_and_rejection();
  test_smooth_position_and_quality_ladder();
  test_stationary_heading_and_yaw_reset();
  puts("adaptive navigation: smooth GNSS, weak low-rate aid, dwell promotion, static yaw, IMU reset passed");
  return 0;
}
