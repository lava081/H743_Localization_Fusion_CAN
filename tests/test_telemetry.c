#include "localization_text.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
int main(int argc,char **argv)
{
  (void)argv;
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
