/* Offline adapter for sparse captured rates. M records are reconstructed
 * samples, not original 100Hz packets. No hardware or vehicle control access. */
#include "fusion_pipeline.h"
#include "fusion_output.h"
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
static WheelSpeedData wheel;
static uint32_t tick;
static uint8_t dual;
const imu_sample_t *yb_mra02_latest(void){return &imu;}
const gnss_sample_t *zed_f9p_latest(f9p_id_t id){return &gnss[id];}
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id){return &stats[id];}
const wheel_sample_t *chassis_can_latest(void){return &can_wheels;}
bool zed_f9p_heading_is_fresh(f9p_id_t id,uint32_t now)
{(void)id;(void)now;return dual;}
static void step(void)
{
  imu.state=SENSOR_ONLINE;imu.raw_valid=imu.euler_valid=1;
  imu.raw_timestamp_ms=imu.euler_timestamp_ms=tick;
  wheel.valid=1;wheel.source=WHEEL_SOURCE_CAN;wheel.vehicle_speed_mps=.067F;wheel.timestamp_ms=tick;
  fusion_pipeline_set_wheel_speed(&wheel);fusion_pipeline_step_100hz(tick);
}
int main(void)
{
  char op;
  while(scanf(" %c",&op)==1) {
    if(op=='R') {
      memset(&imu,0,sizeof(imu));memset(stats,0,sizeof(stats));tick=100;
      assert(scanf("%f %f %f",&imu.euler_rad[0],&imu.euler_rad[1],&imu.euler_rad[2])==3);
      fusion_debug_init();fusion_pipeline_init();
      stats[1].last_valid_tick_ms=tick;stats[1].relpos_last_valid_count=1;stats[1].last_valid_carr=2;
      dual=1;step();dual=0;
    } else if(op=='M') {
      unsigned dt;
      assert(scanf("%u %f %f %f %f %f %f",&dt,&imu.euler_rad[0],&imu.euler_rad[1],&imu.euler_rad[2],
        &imu.gyro_rps[0],&imu.gyro_rps[1],&imu.gyro_rps[2])==7);
      assert(dt>0 && dt<=10);tick+=dt;step();
    } else if(op=='E') {
      FusionPose_t p;assert(Fusion_GetPose(&p));
      printf("%.9f %u\n",remainderf(p.yaw*57.29577951308232F,360.0F),(unsigned)p.heading_valid);
    } else return 2;
  }
  return 0;
}
