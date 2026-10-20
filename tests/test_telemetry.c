#include "localization_text.h"
#include "navigation_text.h"
#include "runtime_budget.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Model only the physical UART drain (115200/10 bytes/s); enqueue, credit,
 * capacity, expiry and priority are the real production implementation. */
static void check_scheduled_uart(const char *navigation,size_t nav_length)
{
  static runtime_tx_queue_t queue;
  char payload[512]={0};uint32_t until=0;unsigned loc=0,nav=0,nav_done=0;
  int busy=0;
  runtime_tx_init(&queue,0);
  for(uint32_t now=0;now<60150U;++now) {
    if(busy && now>=until) {
      const runtime_tx_slot_t *slot=&queue.slots[queue.tail];
      if(slot->data[0]=='N')nav_done++;
      runtime_tx_complete(&queue,1);busy=0;
    }
    if(now<60000U) {
      if(now && now%50U==0U) {assert(runtime_tx_push(&queue,payload,375U,now,1));loc++;}
      if(now && now%500U==0U) (void)runtime_tx_push(&queue,payload,160U,now,0);
      if(now%500U==125U) (void)runtime_tx_push(&queue,payload,300U,now,0);
      if(now%1000U==225U) (void)runtime_tx_push(&queue,payload,230U,now,0);
      if(now%1000U==325U) (void)runtime_tx_push(&queue,payload,180U,now,0);
      if(now%1000U==425U) (void)runtime_tx_push(&queue,payload,280U,now,0);
      if(now%1000U==625U) (void)runtime_tx_push(&queue,payload,350U,now,0);
      if(now%1000U==825U) (void)runtime_tx_push(&queue,payload,12U,now,0);
      if(now%1000U==925U) {assert(runtime_tx_push(&queue,navigation,nav_length,now,0));nav++;}
    }
    if(!busy) {
      const runtime_tx_slot_t *slot=runtime_tx_front(&queue,now);
      if(slot) {busy=1;until=now+((uint32_t)slot->length*1000U+11519U)/11520U;}
    }
  }
  assert(loc==1199U && nav==60U && nav_done==60U);
  assert(queue.stale_drops==0U && queue.max_start_age_ms<150U);
  printf("scheduled UART: 1199 poses, 60 complete NAV, max queue age=%lu ms, diagnostic full=%lu rate=%lu\n",
      (unsigned long)queue.max_start_age_ms,(unsigned long)queue.full_drops,(unsigned long)queue.rate_drops);
}
int main(int argc,char **argv)
{
  (void)argv;
  char diagnostic[NAVIGATION_TEXT_CAPACITY], tiny[8];
  fusion_nav_diag_t nav={0};fusion_frame_t frame={0};WheelSpeedData wheel={0};
  FusionPose_t snapshot={0};yb_mra02_stats_t imu_stats={0};
  nav.aiding_level=nav.aiding_target=1U;nav.aiding_interval_ms=10000U;
  nav.position_corrections=nav.imu_yaw_rejects=UINT32_MAX;
  int count=navigation_text_format(diagnostic,sizeof(diagnostic),UINT32_MAX,
      &nav,&frame,&wheel,&snapshot,&imu_stats,0U);
  assert(count>0 && count<(int)sizeof(diagnostic));
  assert(strstr(diagnostic,",fusion_policy=1,aid_level=1,aid_target=1,aid_interval=10000,"));
  assert(strstr(diagnostic,",imu_raw_age=4294967295,"));
  assert(!navigation_text_format(tiny,sizeof(tiny),0,&nav,&frame,&wheel,&snapshot,&imu_stats,0));
  assert(tiny[0]==0);
  nav.dr_age_ms=nav.aiding_age_ms=nav.rejected_gnss=nav.rejected_heading=UINT32_MAX;
  nav.time_gaps=nav.reanchors=nav.heading_aid_age_ms=UINT32_MAX;
  nav.origin_latitude_deg=-89.89999999;nav.origin_longitude_deg=-179.99999999;
  nav.dr_distance_m=999999.0F;nav.dual_heading_accuracy_deg=180.0F;
  nav.heading_recovery=5U;imu_stats.checksum_error_count=imu_stats.timeout_count=UINT32_MAX;
  nav.imu_yaw_bias_deg=-180.0F;nav.manual_heading_error_deg=5.0F;
  count=navigation_text_format(diagnostic,sizeof(diagnostic),UINT32_MAX,
      &nav,&frame,&wheel,&snapshot,&imu_stats,UINT32_MAX);
  assert(count>0 && count<(int)sizeof(diagnostic));
  assert(strstr(diagnostic,",imu_yaw_bias=-180.000,manual_yaw_err=5.000\r\n"));
  if(argc>1)fputs(diagnostic,stdout);
  if(argc==1)check_scheduled_uart(diagnostic,(size_t)count);
  static runtime_tx_queue_t queue;
  runtime_tx_init(&queue,0);
  assert(runtime_tx_push(&queue,diagnostic,(size_t)count,0,0));
  assert(runtime_tx_push(&queue,diagnostic,512U,0,1));
  char line[512],small[8];
  FusionPose_t p={0};
  p.timestamp_ms=4294967295U;p.latitude=31.23456789;p.longitude=121.12345678;
  p.local_east_m=12.5F;p.local_north_m=-3.25F;p.altitude=14;
  p.vehicle_speed_mps=-2.5F;p.yaw=1.57079632679F;p.position_accuracy=.1F;
  p.position_valid=p.absolute_position_valid=p.heading_valid=p.fused_heading_valid=1U;
  p.speed_valid=p.wheel_valid=1U;p.wheel_source=1U;p.fix_type=3U;p.mode=FUSION_MODE_FULL;
  int n=localization_text_format(line,sizeof(line),&p,90,1,90);
  assert(n>0 && n<512 && (size_t)n==strlen(line));
  assert(strstr(line,",heading=90.000,speed=-2.500,"));
  assert(strstr(line,",lat=31.23456789,lon=121.12345678,"));
  assert(strstr(line,",absolute_position_valid=1,rtk_status=3\r\n"));
  if(argc>1)fputs(line,stdout);
  p.absolute_position_valid=0;p.fix_type=0;p.mode=FUSION_MODE_IMU_WHEEL;
  n=localization_text_format(line,sizeof(line),&p,90,0,90);
  assert(n>0 && strstr(line,",lat=,lon=,x=12.500,y=-3.250,alt=,"));
  assert(strstr(line,",accuracy=,mode=IMU_WHEEL,valid=1,"));
  if(argc>1)fputs(line,stdout);
  p.heading_valid=p.fused_heading_valid=p.speed_valid=p.position_valid=p.wheel_valid=0;
  p.mode=FUSION_MODE_NO_SENSORS;p.wheel_source=0;
  n=localization_text_format(line,sizeof(line),&p,NAN,0,NAN);
  assert(n>0 && strstr(line,",heading=,speed=,accuracy=,"));
  if(argc>1)fputs(line,stdout);
  p.estimate_flags=31U;
  n=localization_text_format(line,sizeof(line),&p,0,0,90);
  assert(n>0 && strstr(line,",heading=90.000,speed=-2.500,"));
  assert(strstr(line,",lat=31.23456789,") && strstr(line,",absolute_position_valid=0,"));
  assert(!localization_text_format(small,sizeof(small),&p,0,0,0) && small[0]==0);
  assert(!localization_text_format(NULL,0,&p,0,0,0));
  localization_fmt_fixed(small,sizeof(small),NAN,3);assert(small[0]==0);
  localization_fmt_fixed(small,sizeof(small),INFINITY,3);assert(small[0]==0);
  localization_fmt_fixed(small,sizeof(small),1e50,3);assert(small[0]==0);
  localization_fmt_fixed(small,sizeof(small),-1.2345,3);assert(!strcmp(small,"-1.235"));
  if(argc==1)puts("telemetry: complete contract, DR validity, missing values, safe formatting passed");
  return 0;
}
