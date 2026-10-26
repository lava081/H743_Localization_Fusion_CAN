#include "gnss_readonly_audit.h"
#include <string.h>
const uint32_t gnss_audit_keys[GNSS_AUDIT_GROUPS][GNSS_AUDIT_KEYS]={
  {0x40530001U,0x10750001U,0x10750004U,0x10760001U,0x10760004U,0x20910300U},
  {0x20910360U,0x20910365U,0x2091036aU,0x2091036fU,0x20910305U,0x209102bfU},
  {0x209102ceU,0x209102d3U,0x2091031aU,0x209102d8U,0x20910383U,0x20030001U},
  {0x1031001fU,0x10310020U,0x10310021U,0x10310022U,0x10310024U,0x10310025U},
  {0x10310001U,0x10310003U,0x10310007U,0x1031000aU,0x1031000dU,0x1031000eU},
  {0x10310018U,0x1031001aU,0x10310012U,0x10310014U,0x10310015U},
  /* RATE-MEAS/NAV/TIMEREF, RTCM DF003 OUT/IN/FILTER (U2/E1 widths). */
  {0x30210001U,0x30210002U,0x20210003U,0x30090001U,0x30090008U,0x20090009U},
  /* Existing UART1/UART2 PVT, RELPOSNED and RXM-RTCM output rates only. */
  {0x20910007U,0x20910008U,0x2091008eU,0x2091008fU,0x20910269U,0x2091026aU}
};
const uint8_t gnss_audit_key_counts[GNSS_AUDIT_GROUPS]={6,6,6,6,6,5,6,6};
static uint32_t get32(const uint8_t *p)
{return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static unsigned width(uint32_t key){return (key>>28)==4U?4U:(key>>28)==3U?2U:1U;}
size_t gnss_audit_query(uint8_t group,uint8_t *p,size_t cap)
{
  if(group>=GNSS_AUDIT_GROUPS || !p)return 0;
  size_t n=12U+4U*gnss_audit_key_counts[group];
  if(cap<n)return 0;
  memset(p,0,n);p[0]=0xb5;p[1]=0x62;p[2]=6;p[3]=0x8b;p[4]=(uint8_t)(n-8U);
  for(unsigned i=0;i<gnss_audit_key_counts[group];i++)
    for(unsigned j=0;j<4;j++)p[10U+4U*i+j]=(uint8_t)(gnss_audit_keys[group][i]>>(8U*j));
  uint8_t a=0,b=0;
  for(size_t i=2;i<n-2U;i++){a=(uint8_t)(a+p[i]);b=(uint8_t)(b+a);}
  p[n-2U]=a;p[n-1U]=b;return n;
}
int gnss_audit_response(uint8_t group,const uint8_t *p,size_t n,uint32_t values[GNSS_AUDIT_KEYS])
{
  if(group>=GNSS_AUDIT_GROUPS || !p || !values || n<4 || n>GNSS_AUDIT_RESPONSE_MAX-8U ||
      p[0]!=1 || p[1] || p[2] || p[3])return 0;
  uint32_t parsed[GNSS_AUDIT_KEYS]={0};unsigned seen=0;size_t pos=4;
  while(pos<n) {
    if(n-pos<4U)return 0;
    uint32_t key=get32(p+pos);pos+=4;
    unsigned i=0;for(;i<gnss_audit_key_counts[group];i++)if(gnss_audit_keys[group][i]==key)break;
    if(i==gnss_audit_key_counts[group] || (seen&(1U<<i)))return 0;
    unsigned size=width(key);if(n-pos<size)return 0;
    uint32_t value=size==4U?get32(p+pos):size==2U?((uint32_t)p[pos]|((uint32_t)p[pos+1U]<<8)):p[pos];pos+=size;
    if((key>>28)==1U && value>1U)return 0;
    parsed[i]=value;seen|=1U<<i;
  }
  if(seen!=((1U<<gnss_audit_key_counts[group])-1U))return 0;
  memcpy(values,parsed,sizeof(parsed));return 1;
}
