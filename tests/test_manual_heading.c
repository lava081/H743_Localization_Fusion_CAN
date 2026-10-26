/* Production fusion, manual offset and trustworthy runtime dual handover.
 * Acquisition alone is mocked; tests never access devices or send commands. */
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "fusion_debug.h"
#include "zed_f9p.h"
#include "yb_mra02.h"
#include "chassis_can.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static imu_sample_t imu;
static gnss_sample_t gnss[2];
static zed_f9p_stats_t stats[2];
static wheel_sample_t can_wheels;
static WheelSpeedData wheel;
static uint32_t tick, motion_tick;
static float motion_turn;
static uint8_t have_motion;
static uint8_t dual_enabled;
const imu_sample_t *yb_mra02_latest(void){return &imu;}
const gnss_sample_t *zed_f9p_latest(f9p_id_t id){return &gnss[id];}
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id){return &stats[id];}
const wheel_sample_t *chassis_can_latest(void){return &can_wheels;}
bool zed_f9p_heading_is_fresh(f9p_id_t id,uint32_t now)
{
  return dual_enabled && stats[id].relpos_last_valid_count &&
      (uint32_t)(now-stats[id].last_valid_tick_ms)<=1500U &&
      stats[id].last_valid_baseline_mm>=ZED_F9P_VEHICLE_BASELINE_MIN_MM &&
      stats[id].last_valid_baseline_mm<=ZED_F9P_VEHICLE_BASELINE_MAX_MM &&
      (stats[id].last_valid_carr==1U || stats[id].last_valid_carr==2U);
}
static FusionPose_t pose(void){FusionPose_t p;assert(Fusion_GetPose(&p));return p;}
static float heading(void){return pose().yaw*57.29577951308232F;}
static float error(float a,float b){return fabsf(remainderf(a-b,360.0F));}
static void reset(void)
{
  memset(&imu,0,sizeof(imu));memset(gnss,0,sizeof(gnss));memset(stats,0,sizeof(stats));
  memset(&wheel,0,sizeof(wheel));tick=100;dual_enabled=0;have_motion=0;motion_tick=tick;motion_turn=0;
  fusion_debug_init();fusion_pipeline_init();
}
static void step(float true_compass,float speed)
{
  imu.gyro_rps[2]=(have_motion && tick!=motion_tick && (uint32_t)(tick-motion_tick)<=50U) ?
      remainderf(true_compass-motion_turn,360.0F)*0.017453292519943295F*1000.0F/
      ((float)(tick-motion_tick)*FUSION_GYRO_YAW_TO_COMPASS_SIGN) : 0.0F;
  motion_tick=tick;motion_turn=true_compass;have_motion=1;
  imu.state=SENSOR_ONLINE;imu.raw_valid=imu.euler_valid=1;
  imu.raw_timestamp_ms=imu.euler_timestamp_ms=imu.timestamp_ms=tick;
  imu.euler_rad[2]=(true_compass-FUSION_MANUAL_HEADING_OFFSET_DEG)*
      (0.017453292519943295F*FUSION_IMU_YAW_TO_COMPASS_SIGN);
  wheel.valid=1;wheel.source=WHEEL_SOURCE_CAN;wheel.timestamp_ms=tick;wheel.vehicle_speed_mps=speed;
  fusion_pipeline_set_wheel_speed(&wheel);fusion_pipeline_step_100hz(tick);tick+=10;
}
static void dual(float compass,uint8_t carrier)
{
  dual_enabled=1;stats[1].last_valid_tick_ms=tick;
  stats[1].last_valid_vehicle_heading_1e5deg=(int32_t)lroundf(compass*100000.0F);
  stats[1].last_valid_baseline_mm=3000;stats[1].rel_acc_heading_1e5deg=100000;
  stats[1].last_valid_carr=carrier;stats[1].relpos_last_valid_count++;
}
static void test_manual_seed_and_reference_reset(void)
{
  reset();step(0,0);
  assert(error(heading(),0)<.001F && pose().heading_valid);
  assert(fusion_navigation_diag()->heading_alignment_source==4);
  assert(!fusion_navigation_diag()->heading_reference_valid);
  assert(fabsf(fusion_navigation_diag()->imu_yaw_bias_deg-FUSION_MANUAL_HEADING_OFFSET_DEG)<.001F);
  assert(fusion_navigation_diag()->manual_heading_error_deg==5.0F);
  step(359,1);step(1,-1);
  assert(error(heading(),1)<.001F); /* wrapping and reverse do not reverse body yaw */
  reset();step(90,1);
  assert(error(heading(),90)<.001F); /* a fixed offset never forces boot north */
  tick+=1000;step(90,1);step(90,1);
  assert(error(heading(),90)<.001F && !fusion_navigation_diag()->heading_reference_valid);
  assert(fusion_navigation_diag()->heading_alignment_source==3); /* unknown interval, held reference */
}
static void test_saved_history_initial_reference(void)
{
  /* Independent numeric check of the deployed historical fit. The old
   * +128.771deg seed misses this expected value by 4.049deg. Both Euler
   * mounting-sign variants retain the independently verified gyro sign. */
  reset();
  imu.state=SENSOR_ONLINE;imu.raw_valid=imu.euler_valid=1;
  imu.raw_timestamp_ms=imu.euler_timestamp_ms=imu.timestamp_ms=tick;
  imu.euler_rad[2]=169.57074327845373F*0.017453292519943295F*
      FUSION_IMU_YAW_TO_COMPASS_SIGN;
  wheel.valid=1;wheel.source=WHEEL_SOURCE_CAN;wheel.timestamp_ms=tick;
  fusion_pipeline_set_wheel_speed(&wheel);fusion_pipeline_step_100hz(tick);
  assert(error(heading(),294.292894510916F)<.002F);
  assert(fusion_navigation_diag()->heading_alignment_source==4);
  assert(!fusion_navigation_diag()->heading_reference_valid);
}
static void test_small_dual_requires_independent_confirmation(void)
{
  for(unsigned carrier=1;carrier<=2;++carrier) {
    reset();step(0,0);
    for(unsigned k=0;k<=450U;++k) {
      if(k%100U==0U)dual(2,(uint8_t)carrier);
      step(0,0);
      if(k<400U)assert(error(heading(),0)<.001F && !fusion_navigation_diag()->heading_reference_valid);
    }
    assert(error(heading(),2)<.001F && fusion_navigation_diag()->heading_reference_valid);
    assert(fusion_navigation_diag()->heading_alignment_source==1);
    assert(isnan(fusion_navigation_diag()->manual_heading_error_deg));
    dual_enabled=0;
    for(unsigned k=0;k<100U;++k)step(0,1);
    assert(error(heading(),2)<.001F); /* calibrated bias persists through dual outage */
  }
}
static void test_reject_stale_bad_baseline_and_poor_accuracy(void)
{
  for(unsigned bad=0;bad<4;++bad) {
    reset();step(0,1);
    for(unsigned k=0;k<1000U;++k) {
      if(k%100U==0U && (bad!=0 || k==0)) {
        dual(30,2);
        if(bad==1)stats[1].last_valid_baseline_mm=21000;
        if(bad==2)stats[1].rel_acc_heading_1e5deg=600000;
        if(bad==3)stats[1].last_valid_carr=0;
      }
      step(0,1);
    }
    assert(error(heading(),0)<.001F && !fusion_navigation_diag()->heading_reference_valid);
    assert(fusion_navigation_diag()->heading_alignment_source==4);
  }
  reset();step(0,1);
  for(unsigned k=0;k<1000U;++k) {
    if(k%100U==0U)dual((k/100U)%2U?90:180,2);
    step(0,1);
  }
  assert(error(heading(),0)<.001F && !fusion_navigation_diag()->heading_reference_valid);
}
static void test_large_dual_handover_at_rest_and_signed_turning_motion(void)
{
  for(unsigned scenario=0;scenario<3;++scenario) {
    reset();step(0,scenario==0?0:scenario==1?1:-1);
    for(unsigned k=0;k<4000U;++k) {
      float turn=scenario==0?0:.01F*(float)k;
      if(k%100U==0U)dual(120+turn,2);
      float before=heading();step(turn,scenario==0?0:scenario==1?1:-1);
      assert(error(heading(),before)<=5.02F);
      if(k<400U)assert(error(heading(),turn)<.002F);
    }
    assert(error(heading(),120+(scenario==0?0:39.99F))<.2F);
    assert(fusion_navigation_diag()->heading_reference_valid);
  }
}
static void test_single_receiver_course_cannot_replace_initial_mount_offset(void)
{
  reset();step(0,5);
  for(unsigned k=0;k<800U;++k) {
    if(k%100U==0U) {
      gnss[0].state=SENSOR_ONLINE;gnss[0].timestamp_ms=tick;
      gnss[0].latitude_deg=31;gnss[0].longitude_deg=121;
      gnss[0].horizontal_accuracy_m=.1F;gnss[0].rtk_status=3;
      gnss[0].velocity_vector_valid=1;gnss[0].velocity_accuracy_mps=.1F;
      gnss[0].velocity_east_mps=5;gnss[0].velocity_north_mps=0;
    }
    step(0,5);
  }
  assert(error(heading(),0)<.001F && fusion_navigation_diag()->heading_alignment_source==4);
  assert(!fusion_navigation_diag()->heading_reference_valid);
}
static void test_fast_source_rebuild_preserves_manual_seed_once(void)
{
  reset();imu.source_epoch=1;step(40,5);
  float held=heading();assert(error(held,40)<.001F);
  imu.source_epoch=2;step(40,5);
  assert(error(heading(),held)<.001F && pose().heading_valid);
  assert(fusion_navigation_diag()->heading_alignment_source==3U);
  assert(!fusion_navigation_diag()->heading_reference_valid);
  for(unsigned k=0;k<1000U;++k) {
    if(k%100U==0U) {
      gnss[0].state=SENSOR_ONLINE;gnss[0].timestamp_ms=tick;
      gnss[0].latitude_deg=31;gnss[0].longitude_deg=121;
      gnss[0].horizontal_accuracy_m=.1F;gnss[0].rtk_status=3;
      gnss[0].velocity_vector_valid=1;gnss[0].velocity_accuracy_mps=.1F;
      gnss[0].velocity_east_mps=5;gnss[0].velocity_north_mps=0;
    }
    step(40,5);
  }
  assert(error(heading(),held)<.001F); /* neither double seed nor course replacement */
  for(unsigned k=0;k<2400U;++k) {
    if(k%100U==0U)dual(70,2);
    float previous=heading();step(40,5);
    assert(error(heading(),previous)<=5.001F);
    if(k<400U)assert(error(heading(),held)<.001F); /* same distinct epochs/dwell after rebuild */
  }
  assert(error(heading(),70)<.1F && fusion_navigation_diag()->heading_reference_valid);
}

int main(void)
{
  test_fast_source_rebuild_preserves_manual_seed_once();
  test_saved_history_initial_reference();
  test_manual_seed_and_reference_reset();
  test_small_dual_requires_independent_confirmation();
  test_reject_stale_bad_baseline_and_poor_accuracy();
  test_single_receiver_course_cannot_replace_initial_mount_offset();
  test_large_dual_handover_at_rest_and_signed_turning_motion();
  puts("manual north offset: correct frame, no boot-zero, float/fixed runtime confirmation, rejection and bounded stationary/forward/reverse turn handover passed");
  return 0;
}
