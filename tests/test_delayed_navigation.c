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
static imu_sample_t imu;static gnss_sample_t gnss[2];static zed_f9p_stats_t stats[2];
static wheel_sample_t can_state;static uint32_t tick;static uint8_t timed;
const imu_sample_t *yb_mra02_latest(void){return &imu;}
const gnss_sample_t *zed_f9p_latest(f9p_id_t id){return &gnss[id];}
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id){return &stats[id];}
const wheel_sample_t *chassis_can_latest(void){return &can_state;}
bool zed_f9p_heading_is_fresh(f9p_id_t id,uint32_t now)
{return id==F9P_B && stats[1].relpos_last_valid_count && now-stats[1].last_valid_tick_ms<=1500;}
static void eval_clock(fusion_timing_snapshot_t *t)
{t->evaluation_tick_us=(uint64_t)tick*1000;t->evaluation_time_valid=1;t->counter_epoch=1;}
static int measurement(unsigned source,uint32_t tow,uint64_t now,uint64_t *out)
{(void)source;(void)now;if(!timed)return 0;*out=(uint64_t)tow*1000;return 1;}
static double run(float speed,uint8_t turn,uint8_t enable,unsigned delay_steps,uint8_t interrupt)
{
  memset(&imu,0,sizeof(imu));memset(gnss,0,sizeof(gnss));memset(stats,0,sizeof(stats));
  fusion_debug_init();fusion_pipeline_init();fusion_pipeline_set_time_interfaces(eval_clock,measurement);timed=enable;
  double e[701]={0},n[701]={0},heading[701]={0};float previous_e=0,previous_n=speed;
  FusionPose_t p={0};uint64_t previous_aid_sequence=0,previous_aid_tick=0;
  for(unsigned i=0;i<=700;++i) {
    tick=100+i*10;
    double rate=turn && i>=200?10.0:0.0;
    if(i)heading[i]=heading[i-1]+rate*0.01;
    float east=speed*sinf((float)(heading[i]*0.017453292519943295));
    float north=speed*cosf((float)(heading[i]*0.017453292519943295));
    if(i){e[i]=e[i-1]+0.005*(previous_e+east);n[i]=n[i-1]+0.005*(previous_n+north);}
    previous_e=east;previous_n=north;
    imu.state=SENSOR_ONLINE;imu.raw_valid=imu.euler_valid=true;
    imu.timestamp_ms=imu.raw_timestamp_ms=imu.euler_timestamp_ms=tick;
    imu.euler_rad[2]=(float)(heading[i]*0.017453292519943295*FUSION_IMU_YAW_TO_COMPASS_SIGN);
    imu.gyro_rps[2]=(float)(rate*0.017453292519943295/FUSION_GYRO_YAW_TO_COMPASS_SIGN);
    if(interrupt && i>=350 && i<=355)imu.raw_valid=false;
    WheelSpeedData wheel={.timestamp_ms=tick,.vehicle_speed_mps=speed,.valid=1,.source=WHEEL_SOURCE_CAN};
    fusion_pipeline_set_wheel_speed(&wheel);
    if(i%100==0) {
      unsigned sample=i>=delay_steps?i-delay_steps:0;
      gnss[0]=(gnss_sample_t){.timestamp_ms=tick,.itow_ms=100+sample*10,.source_epoch=1,
        .source_sequence=i/100+1,.receive_tick_us=(uint64_t)tick*1000,.receive_time_valid=1,
        .horizontal_accuracy_m=0.05F,.height_m=1,.rtk_status=3,.state=SENSOR_ONLINE,.position_observed=1};
      Fusion_Dr_EnuToWgs84(31,121,e[sample],n[sample],&gnss[0].latitude_deg,&gnss[0].longitude_deg);
      stats[1].last_valid_tick_ms=tick;stats[1].last_valid_itow_ms=100+sample*10;
      stats[1].last_valid_vehicle_heading_1e5deg=(int32_t)lround(heading[sample]*100000);
      stats[1].last_valid_carr=2;stats[1].last_valid_baseline_mm=3000;stats[1].relpos_last_valid_count++;
    }
    fusion_pipeline_step_100hz(tick);assert(Fusion_GetPose(&p));
    if(i%100 && previous_aid_sequence) {
      assert(p.timing.gnss_aid.source_sequence==previous_aid_sequence);
      assert(p.timing.gnss_aid.event_tick_us==previous_aid_tick);
    }
    previous_aid_sequence=p.timing.gnss_aid.source_sequence;
    previous_aid_tick=p.timing.gnss_aid.event_tick_us;
    if(enable && i>150) {
      assert(p.timing.pose_sequence==i+1 && p.timing.evaluation_tick_us==(uint64_t)tick*1000);
      assert(p.timing.origin_valid && fabs(p.timing.origin_lat-31)<1e-9 && !p.timing.input_time_qualified);
    }
  }
  double error=hypot(p.local_east_m-e[700],p.local_north_m-n[700]);
  printf("delayed speed%.1f turn%u timed%u delay%u gap%u error%.6f corrections%u\n",(double)speed,turn,enable,delay_steps,interrupt,error,fusion_navigation_diag()->position_corrections);
  if(enable) {
    assert(p.timing.gnss_aid.event==9);
    fusion_pipeline_invalidate_timing();
    tick+=10;imu.timestamp_ms=imu.raw_timestamp_ms=imu.euler_timestamp_ms=tick;
    fusion_pipeline_step_100hz(tick);assert(Fusion_GetPose(&p));
    assert(!p.timing.gnss_aid.source_sequence && !p.timing.gnss_aid.event_time_valid);
  }
  return error;
}
int main(void)
{
  for(unsigned turn=0;turn<2;++turn)for(unsigned reverse=0;reverse<2;++reverse) {
    float speed=reverse?-2.0F:2.0F;double corrected=run(speed,turn,1,20,0),legacy=run(speed,turn,0,20,0);
    assert(corrected<0.12);assert(legacy>corrected+0.1);
    (void)run(speed,turn,1,60,0); /* Known600ms epochs exceed500ms history. */
    assert(fusion_navigation_diag()->position_corrections==1);
    assert(fusion_navigation_diag()->rejected_gnss>0);
    (void)run(speed,turn,1,20,1); /* Input outage cannot be interpolated through. */
  }
  puts("delayed GNSS production pipeline: forward/reverse/turning epochs transported through bounded history passed");
  return 0;
}
