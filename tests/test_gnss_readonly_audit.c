#include "gnss_readonly_audit.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static void put32(uint8_t *p,uint32_t x){for(unsigned j=0;j<4;j++)p[j]=(uint8_t)(x>>(8*j));}
int main(void)
{
  for(uint8_t g=0;g<GNSS_AUDIT_GROUPS;g++) {
    uint8_t frame[GNSS_AUDIT_QUERY_MAX],p[GNSS_AUDIT_RESPONSE_MAX]={1,0,0,0};
    size_t n=gnss_audit_query(g,frame,sizeof(frame));assert(n==12U+4U*gnss_audit_key_counts[g]);
    assert(frame[2]==6 && frame[3]==0x8b && !frame[6] && !frame[7] && !frame[8] && !frame[9]);
    uint8_t a=0,b=0;for(size_t i=2;i<n-2;i++){a+=frame[i];b+=a;}
    assert(a==frame[n-2] && b==frame[n-1]);
    assert(!gnss_audit_query(g,frame,n-1));
    size_t pos=4;uint32_t values[6],unchanged[6];memset(values,0xa5,sizeof(values));
    memcpy(unchanged,values,sizeof(values));
    for(unsigned i=0;i<gnss_audit_key_counts[g];i++) {
      uint32_t k=gnss_audit_keys[g][i];put32(p+pos,k);pos+=4;
      if((k>>28)==4){put32(p+pos,115200);pos+=4;}
      else if((k>>28)==3){p[pos++]=0xe8;p[pos++]=3;}else p[pos++]=1;
    }
    assert(pos+8<=GNSS_AUDIT_RESPONSE_MAX);
    assert(!gnss_audit_response(g,p,pos-1,values));assert(!memcmp(values,unchanged,sizeof(values)));
    p[1]=1;assert(!gnss_audit_response(g,p,pos,values));p[1]=0;
    p[2]=1;assert(!gnss_audit_response(g,p,pos,values));p[2]=0;
    p[0]=0;assert(!gnss_audit_response(g,p,pos,values));p[0]=1;
    uint8_t type=p[7];p[7]^=0x10;assert(!gnss_audit_response(g,p,pos,values));p[7]=type;
    uint8_t saved=p[4];p[4]^=0x80;assert(!gnss_audit_response(g,p,pos,values));p[4]=saved;
    /* Duplicate key must never become partial success. */
    size_t second=8U+((gnss_audit_keys[g][0]>>28)==4?4U:(gnss_audit_keys[g][0]>>28)==3?2U:1U);
    uint8_t key[4];memcpy(key,p+second,4);memcpy(p+second,p+4,4);
    assert(!gnss_audit_response(g,p,pos,values));memcpy(p+second,key,4);
    assert(gnss_audit_response(g,p,pos,values));assert(values[0]==(g==0?115200U:g==6?1000U:1U));
    if(g==6){p[8]=255;p[9]=255;assert(gnss_audit_response(g,p,pos,values));assert(values[0]==65535U);}
    if((gnss_audit_keys[g][0]>>28)==1){p[8]=2;assert(!gnss_audit_response(g,p,pos,values));}
  }
  assert(!gnss_audit_query(GNSS_AUDIT_GROUPS,0,0));assert(!gnss_audit_response(GNSS_AUDIT_GROUPS,0,0,0));
  puts("readonly GNSS audit: all eight exact-key groups and malformed-response cases passed");return 0;
}
