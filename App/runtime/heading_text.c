#include "heading_text.h"
#include "localization_text.h"
#include <stdio.h>
int heading_text_format(char *line,size_t capacity,uint32_t ts,uint32_t seq,
    float imu,float dual,uint8_t dual_valid,uint8_t dual_carr,uint32_t dual_age,
    float error,float fused,const char *source)
{
  char imu_s[24],dual_s[24],err_s[24],fused_s[24];
  if(!line || !capacity)return 0;
  localization_fmt_fixed(imu_s,sizeof(imu_s),imu,3);
  localization_fmt_fixed(dual_s,sizeof(dual_s),dual,3);
  localization_fmt_fixed(err_s,sizeof(err_s),error,3);
  localization_fmt_fixed(fused_s,sizeof(fused_s),fused,3);
  int n=snprintf(line,capacity,
      "HEADING_FUSION,ts=%lu,seq=%lu,imu=%s,dual=%s,dual_valid=%u,dual_carr=%u,dual_age=%lu,error=%s,fused=%s,source=%s\r\n",
      (unsigned long)ts,(unsigned long)seq,imu_s,dual_s,(unsigned)dual_valid,
      (unsigned)dual_carr,(unsigned long)dual_age,err_s,fused_s,source?source:"NONE");
  if(n>0 && (size_t)n<capacity)return n;
  line[0]=0;return 0;
}
