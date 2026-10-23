#include "localization_text.h"
#include "navigation_text.h"
#include "runtime_budget.h"
#include "pps_time.h"
#include "heading_text.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Model only the physical UART drain (production USART1 rate/10 bytes/s); enqueue, credit,
 * capacity, expiry and priority are the real production implementation. */
typedef struct {
  unsigned accepted[10], completed[10], max_enqueue_gap[10], max_complete_gap[10];
  uint32_t max_start_age, full, rate, stale;
} uart_evidence_t;
static uart_evidence_t check_scheduled_uart(const char *navigation,size_t nav_length,int with_time,int bounds)
{
  static runtime_tx_queue_t queue;
  static const char *const names[10]={"LOCALIZATION","HEADING","WHEEL","F9P","RTK",
      "DUAL","RUNTIME","TIME","ALIVE","NAV"};
  const unsigned phases[10]={0U,0U,15U,225U,325U,425U,625U,725U,825U,925U};
  const unsigned periods[10]={50U,50U,50U,1000U,1000U,1000U,1000U,1000U,1000U,1000U};
  unsigned lengths[10]={375U,200U,400U,230U,180U,280U,350U,0U,12U,(unsigned)nav_length};
  uart_evidence_t result={0};
  unsigned last_enqueue[10]={0},last_complete[10]={0};
  uint32_t until=0;int busy=0;
  char time_line[PPS_TIME_TEXT_CAPACITY],payload[RUNTIME_TX_MAX_BYTES]={0};
  pps_time_snapshot_t time_snapshot={0};
  time_snapshot.state=(pps_time_state_t){UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,
    UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,1U,1U,1U,1U};
  time_snapshot.ts=time_snapshot.timer_now_us=time_snapshot.age_ms=UINT32_MAX;
  time_snapshot.period_valid=1U;
  int time_length=pps_time_format(time_line,sizeof(time_line),&time_snapshot);
  assert(time_length==410);lengths[7]=(unsigned)time_length;
  if(bounds) {
    lengths[0]=lengths[1]=lengths[2]=lengths[3]=lengths[6]=511U;
    lengths[4]=lengths[5]=383U;lengths[9]=1023U;
  }
  runtime_tx_init(&queue,0);
  for(uint32_t now=0;now<60150U;++now) {
    if(busy && now>=until) {
      unsigned id=queue.slots[queue.tail].data[0];assert(id<10U);
      if(result.completed[id] && now-last_complete[id]>result.max_complete_gap[id])
        result.max_complete_gap[id]=now-last_complete[id];
      last_complete[id]=now;result.completed[id]++;
      runtime_tx_complete(&queue,1);busy=0;
    }
    if(now<60000U) for(unsigned id=0U;id<10U;++id) {
      if((id==7U && !with_time) || (id<2U && !now) || (now%periods[id]!=phases[id] && !(id==1U && now==50U)))continue;
      if(id==7U)memcpy(payload,time_line,(size_t)time_length);
      if(id==9U)memcpy(payload,navigation,nav_length);
      payload[0]=(char)id; /* Test-only frame identity, unchanged physical size. */
      int accepted=runtime_tx_push(&queue,payload,lengths[id],now,id==0U);
      if(id==0U)assert(accepted);
      if(accepted) {
        if(result.accepted[id] && now-last_enqueue[id]>result.max_enqueue_gap[id])
          result.max_enqueue_gap[id]=now-last_enqueue[id];
        last_enqueue[id]=now;result.accepted[id]++;
      }
    }
    if(!busy) {
      const runtime_tx_slot_t *slot=runtime_tx_front(&queue,now);
      if(slot) {busy=1;until=now+((uint32_t)slot->length*1000U+RUNTIME_UART_WIRE_BYTES_PER_SECOND-1U)/RUNTIME_UART_WIRE_BYTES_PER_SECOND;}
    }
  }
  result.max_start_age=queue.max_start_age_ms;result.full=queue.full_drops;
  result.rate=queue.rate_drops;result.stale=queue.stale_drops;
  assert(RUNTIME_UART_BAUD==1000000U && RUNTIME_UART_BYTES_PER_SECOND==90000U);
  assert(result.accepted[0]==1199U && result.accepted[1]==1199U && result.accepted[2]==1200U);
  for(unsigned id=3U;id<10U;++id)if(id!=7U || with_time)assert(result.accepted[id]==60U);
  for(unsigned id=0U;id<10U;++id)assert(result.accepted[id]==result.completed[id]);
  assert(!queue.full_drops && !queue.rate_drops);
  assert(!result.stale && result.max_start_age<150U);
  printf("UART with_time=%d bounds=%d full=%lu rate=%lu stale=%lu max_start_age=%lu\n",with_time,bounds,
      (unsigned long)result.full,(unsigned long)result.rate,(unsigned long)result.stale,
      (unsigned long)result.max_start_age);
  for(unsigned id=0U;id<10U;++id) printf("%s phase=%u period=%u bytes=%u accepted=%u completed=%u max_enqueue_gap=%u max_complete_gap=%u\n",
      names[id],phases[id],periods[id],lengths[id],result.accepted[id],result.completed[id],
      result.max_enqueue_gap[id],result.max_complete_gap[id]);
  return result;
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
  if(argc==1) {
    uart_evidence_t baseline=check_scheduled_uart(diagnostic,(size_t)count,0,0);
    uart_evidence_t candidate=check_scheduled_uart(diagnostic,(size_t)count,1,0);
    (void)check_scheduled_uart(diagnostic,(size_t)count,1,1);
    for(unsigned id=0U;id<10U;++id) {
      if(id==7U)continue;
      assert(candidate.accepted[id]>=baseline.accepted[id]);
      assert(candidate.completed[id]>=baseline.completed[id]);
      assert(candidate.max_enqueue_gap[id]<=baseline.max_enqueue_gap[id]);
      assert(candidate.max_complete_gap[id]<=baseline.max_complete_gap[id]);
    }
    assert(candidate.accepted[7]==60U && candidate.completed[7]==60U);
    assert(candidate.max_enqueue_gap[7]==1000U && candidate.max_complete_gap[7]<=1000U);
    assert(candidate.max_start_age<=baseline.max_start_age && candidate.rate<=baseline.rate);
  }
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
  char heading[HEADING_TEXT_CAPACITY];
  n=heading_text_format(heading,sizeof(heading),p.timestamp_ms,UINT32_MAX,
      359.999F,180.0F,1U,2U,UINT32_MAX,-179.999F,90.0F,"IMU_MANUAL_COARSE");
  assert(n>0 && n<(int)sizeof(heading));
  assert(strstr(heading,"HEADING_FUSION,ts=4294967295,seq=4294967295,"));
  assert(strstr(heading,"source=IMU_MANUAL_COARSE\r\n"));
  if(argc>1)fputs(heading,stdout);
  assert(!heading_text_format(tiny,sizeof(tiny),0U,0U,NAN,NAN,0U,0U,0U,NAN,NAN,NULL));
  assert(tiny[0]==0);
  n=heading_text_format(heading,sizeof(heading),0U,0U,NAN,NAN,0U,0U,UINT32_MAX,NAN,NAN,NULL);
  assert(n>0 && strstr(heading,",imu=,dual=,dual_valid=0,"));
  assert(strstr(heading,",error=,fused=,source=NONE\r\n"));
  if(argc==1)puts("telemetry: complete contract, DR validity, missing values, safe formatting passed");
  return 0;
}
