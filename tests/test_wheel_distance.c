/* Full production ADC decoder -> selector -> navigation -> text chain.
 * Sensor samples are synthetic; geometry and input frequency are independent
 * reference values from the confirmed 650mm tire / 160 pulses per revolution. */
#include "physical_wheel_speed.h"
#include "wheel_speed_manager.h"
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "fusion_dr.h"
#include "localization_text.h"
#include "fusion_debug.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
uint32_t host_irq_mask;
volatile uint32_t g_boot_fault_code,g_boot_hal_status,g_boot_dma_error;
static uint32_t tick,sample_index;
static imu_sample_t imu;
static gnss_sample_t gnss[2];
static zed_f9p_stats_t stats[2];
static wheel_sample_t can_wheel;
uint32_t HAL_GetTick(void){return tick;}
const imu_sample_t *yb_mra02_latest(void){return &imu;}
const gnss_sample_t *zed_f9p_latest(f9p_id_t id){return &gnss[id];}
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id){return &stats[id];}
const wheel_sample_t *chassis_can_latest(void){return &can_wheel;}
bool zed_f9p_heading_is_fresh(f9p_id_t id,uint32_t now)
{return stats[id].relpos_last_valid_count && (uint32_t)(now-stats[id].last_valid_tick_ms)<=1500U;}
static void feed_ms(unsigned reverse)
{
  uint16_t adc[200];
  for(unsigned j=0;j<100U;++j) {
    unsigned phase=sample_index++%625U;
    adc[j*2U]=phase<(reverse?20U:10U)?1500U:1000U;
    adc[j*2U+1U]=phase<(reverse?10U:20U)?1500U:1000U;
  }
  PhysicalWheelSpeed_ProcessDMA(adc,200U);tick++;
}
static void fix(double north)
{
  gnss[0].state=SENSOR_ONLINE;gnss[0].timestamp_ms=tick;
  Fusion_Dr_EnuToWgs84(31,121,0,north,&gnss[0].latitude_deg,&gnss[0].longitude_deg);
  gnss[0].height_m=10;gnss[0].horizontal_accuracy_m=.02F;gnss[0].rtk_status=3;
  stats[1].last_valid_tick_ms=tick;stats[1].relpos_last_valid_count++;stats[1].last_valid_carr=2;
}
static FusionPose_t navigate(void)
{
  PhysicalWheelSpeed p;WheelSpeedData w;FusionPose_t result;
  PhysicalWheelSpeed_Update(tick);PhysicalWheelSpeed_GetLatest(tick,&p);
  WheelSpeedManager_Update(tick,&p,NULL);WheelSpeedManager_GetLatest(&w);
  assert(w.valid && w.source==WHEEL_SOURCE_PHYSICAL && !w.direction_mismatch);
  imu.state=SENSOR_ONLINE;imu.raw_valid=imu.euler_valid=1;
  imu.raw_timestamp_ms=imu.euler_timestamp_ms=tick;
  fusion_pipeline_set_wheel_speed(&w);fusion_pipeline_step_100hz(tick);
  assert(Fusion_GetPose(&result));return result;
}
int main(void)
{
  for(unsigned reverse=0;reverse<2U;++reverse) {
    memset(&imu,0,sizeof(imu));memset(gnss,0,sizeof(gnss));memset(stats,0,sizeof(stats));
    tick=sample_index=0;PhysicalWheelSpeed_HostReset();WheelSpeedManager_Init();
    fusion_debug_init();fusion_pipeline_init();
    for(unsigned ms=0;ms<100U;++ms)feed_ms(reverse);
    const double speed=(reverse?-1:1)*3.14159265358979323846*.650;
    fix(0);FusionPose_t p=navigate();assert(p.absolute_position_valid);
    for(unsigned k=1;k<=600U;++k) {
      for(unsigned ms=0;ms<10U;++ms)feed_ms(reverse);
      if(k%100U==0U && (k<=100U || k>=500U))fix(speed*.01*k);
      p=navigate();
      assert(p.position_valid && p.heading_valid && p.wheel_source==WHEEL_SOURCE_PHYSICAL);
      assert(fabs(p.vehicle_speed_mps-speed)<.00001);
      assert(fabs(p.local_north_m-speed*.01*k)<.002);
      assert(fabs(p.local_east_m)<.00001);
      if(k==400U)assert(!p.absolute_position_valid && fusion_navigation_diag()->dr_active);
    }
    char line[768];assert(localization_text_format(line,sizeof(line),&p,0,0,0)>0);
    assert(strstr(line,reverse?",speed=-2.042,":",speed=2.042,"));
    assert(strstr(line,",wheel_source=PHYSICAL,"));
    assert(fabs(p.local_north_m-speed*6)<.002);
  }
  puts("physical ADC -> selector -> fusion/text: +/- one revolution/s, 6s including GNSS outage, distance 12.2522m passed");
  return 0;
}
