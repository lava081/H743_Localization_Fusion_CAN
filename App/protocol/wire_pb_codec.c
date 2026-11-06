/* Canonical contract: protocol/h743/v3/h743.proto; generated, do not edit. */
/* Canonical contract: protocol/h743/v3/h743.proto. Included by generated codec. */
#include <limits.h>
#include <math.h>
#include <string.h>
#include "pb_encode.h"
#include "pb_decode.h"
#include "h743.pb.h"
#include "wire_pb_codec.h"
#if defined(PB_ENABLE_MALLOC)
#error "H743 protocol forbids heap allocation"
#endif
#if !defined(PB_BUFFER_ONLY)
#error "H743 protocol requires bounded buffer streams"
#endif
typedef struct wire_pb_spec wire_pb_spec;
typedef struct {
 const wire_pb_spec *child;
 const int64_t *allowed;
 uint32_t limit,lower;
 uint8_t mode,bits,count,has_limit;
} wire_pb_field;
/* semantic: 0 ordinary, 1 probe residence, 2 coarse UTC closed interval. */
struct wire_pb_spec { const wire_pb_field *fields; uint8_t count,semantic; };
static int64_t wire_pb_utc_second(int64_t value) {
 int64_t second=value/INT64_C(1000000000);
 if(value<0 && value%INT64_C(1000000000))--second;
 return second;
}
static int wire_pb_semantics(const wire_pb_spec *spec,uint64_t anchor,uint64_t span) {
 if(spec->semantic==1)return anchor<=UINT64_MAX-span;
 if(spec->semantic==2) {
  int64_t lower;memcpy(&lower,&anchor,sizeof(lower));
  if(span>=UINT64_C(1000000000) || lower>INT64_MAX-(int64_t)span)return 0;
  int64_t upper=lower+(int64_t)span;
  return wire_pb_utc_second(lower)==wire_pb_utc_second(upper);
 }
 return 1;
}
static uint64_t wire_pb_le(const uint8_t *p,size_t n) {
 uint64_t v=0; for(size_t i=0;i<n;++i)v|=(uint64_t)p[i]<<(8*i); return v;
}
static void wire_pb_put(uint8_t *p,uint64_t v,size_t n) {
 for(size_t i=0;i<n;++i)p[i]=(uint8_t)(v>>(8*i));
}
static int64_t wire_pb_signed(uint64_t value,unsigned bits) {
 if(bits<64 && (value&(UINT64_C(1)<<(bits-1))))value|=~((UINT64_C(1)<<bits)-1);
 int64_t result; memcpy(&result,&value,sizeof(result));return result;
}
static int wire_pb_varint(const uint8_t *in,size_t n,size_t *at,uint64_t *value) {
 uint64_t v=0;
 for(unsigned i=0;i<10;++i) {
  if(*at>=n)return 0;
  uint8_t b=in[(*at)++];
  if(i==9 && b>1)return 0;
  v|=(uint64_t)(b&127)<<(7*i);
  if(!(b&128)) { if(i && !b)return 0; *value=v;return 1; }
 }
 return 0;
}
static int wire_pb_scan(const wire_pb_spec *spec,const uint8_t *in,size_t n,unsigned depth) {
 if(!spec || depth>1 || spec->count>63 || (!in && n))return 0;
 uint64_t seen=0,m2=0,delta=0,blob_length=0;size_t at=0;
 while(at<n) {
  uint64_t tag,value=0;
  if(!wire_pb_varint(in,n,&at,&tag) || tag<8 || tag>>3>spec->count)return 0;
  unsigned number=(unsigned)(tag>>3)-1;
  uint64_t bit=UINT64_C(1)<<number;
  if(seen&bit)return 0;
  seen|=bit;
  const wire_pb_field *f=&spec->fields[number];
  unsigned expected=f->mode==2?5:(f->mode==3||f->mode==4)?1:(f->mode>=5&&f->mode<=7)||f->mode==9?2:0;
  if((tag&7)!=expected)return 0;
  if(expected==0) {
   if(!wire_pb_varint(in,n,&at,&value))return 0;
   if(f->mode==8 && value>1)return 0;
   if(f->bits<64 && value>=(UINT64_C(1)<<f->bits))return 0;
   if(f->has_limit && (value<f->lower || value>f->limit))return 0;
   if(spec->semantic<=2 && spec->semantic && number==2)delta=value;
   if(spec->semantic==3 && number==2)m2=value;
   if(spec->semantic==3 && number==3)delta=value;
   if(spec->semantic==4 && number==9)m2=value;
   int64_t logical=f->mode==1?(int64_t)(value>>1):(int64_t)value;
   if(f->mode==1 && (value&1))logical=-logical-1;
   if(f->count) {
    unsigned i=0;while(i<f->count && logical!=f->allowed[i])++i;
    if(i==f->count)return 0;
   }
  } else if(expected==1 || expected==5) {
   size_t width=expected==1?8:4;
   if(n-at<width)return 0;
   value=wire_pb_le(in+at,width);at+=width;
   if(spec->semantic<=2 && spec->semantic && number==1)m2=value;
   if(f->mode==2) { uint32_t b=(uint32_t)value;float v;memcpy(&v,&b,4);if(isinf(v)||(!f->bits && isnan(v)))return 0; }
   if(f->mode==3) { double v;memcpy(&v,&value,8);if(isinf(v)||(!f->bits && isnan(v)))return 0; }
  } else {
   if(!wire_pb_varint(in,n,&at,&value) || value>n-at)return 0;
   size_t length=(size_t)value;
   if(f->mode==5 && length!=f->bits)return 0;
   if(f->mode==9) { if(length<f->limit || length>f->bits)return 0;blob_length=length; }
   if(f->mode==6) {
    if(!length || length>63)return 0;
    for(size_t i=0;i<length;++i)if(in[at+i]<32 || in[at+i]>126)return 0;
   }
   if(f->mode==7 && !wire_pb_scan(f->child,in+at,length,depth+1))return 0;
   at+=length;
  }
 }
 if(spec->semantic==3 && (m2>delta || blob_length>delta-m2))return 0;
 if(spec->semantic==4 && ((m2 && !blob_length) || (!m2 && blob_length)))return 0;
 return seen==((UINT64_C(1)<<spec->count)-1) && wire_pb_semantics(spec,m2,delta);
}

static const int64_t allowed_0[]={0,1,2,3,4,5,6,7,8,9,10};
static const int64_t allowed_1[]={0,1};
static const int64_t allowed_2[]={0,1,2,3,4,5,6,7};
static const int64_t allowed_3[]={0,1,2};
static const int64_t allowed_4[]={0,1,2,3,4,5,6,7,8,9};
static const int64_t allowed_5[]={0,1,2,3};
static const int64_t allowed_6[]={1000000};
static const int64_t allowed_7[]={-1,0,1,2};
static const int64_t allowed_8[]={0,1,2,3,4};
static const int64_t allowed_9[]={10,11};
static const int64_t allowed_10[]={0,1,2,3,4,5};
static const int64_t allowed_11[]={0,64};
static const int64_t allowed_12[]={0,1,2,3,4,5,6};
static const int64_t allowed_13[]={0,1,2,3,4,5,6,7,8,9,10,11,12,13};
static const int64_t allowed_14[]={20};
static const int64_t allowed_15[]={30};
static const int64_t allowed_16[]={0};
static const wire_pb_spec spec_InputTime;
static const wire_pb_field fields_InputTime[]={
{NULL,NULL,0,0,0,16,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,allowed_0,0,0,0,8,11,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,64,0,0},
};
static const wire_pb_spec spec_InputTime={fields_InputTime,12,0};
static const wire_pb_field fields_HELLO[]={
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,5,12,0,0},
{NULL,NULL,0,0,6,0,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
};
static const wire_pb_spec spec_HELLO={fields_HELLO,8,0};
static const wire_pb_field fields_LOCALIZATION[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_2,0,0,0,8,8,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,0,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_3,0,0,0,8,3,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
};
static const wire_pb_spec spec_LOCALIZATION={fields_LOCALIZATION,23,0};
static const wire_pb_field fields_HEADING_FUSION[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_4,0,0,0,8,10,0},
};
static const wire_pb_spec spec_HEADING_FUSION={fields_HEADING_FUSION,10,0};
static const wire_pb_field fields_WHEEL[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_3,0,0,0,8,3,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
};
static const wire_pb_spec spec_WHEEL={fields_WHEEL,24,0};
static const wire_pb_field fields_NAV_DIAG[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
};
static const wire_pb_spec spec_NAV_DIAG={fields_NAV_DIAG,48,0};
static const wire_pb_field fields_RUNTIME_DIAG[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,6,0,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
};
static const wire_pb_spec spec_RUNTIME_DIAG={fields_RUNTIME_DIAG,20,0};
static const wire_pb_field fields_F9P_DIAG[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
};
static const wire_pb_spec spec_F9P_DIAG={fields_F9P_DIAG,16,0};
static const wire_pb_field fields_RTK_DIAG[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_5,0,0,0,8,4,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_5,0,0,0,8,4,0},
{NULL,NULL,0,0,0,32,0,0},
};
static const wire_pb_spec spec_RTK_DIAG={fields_RTK_DIAG,14,0};
static const wire_pb_field fields_DUAL_GNSS[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,1,32,0,0},
{NULL,NULL,0,0,1,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,1,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
};
static const wire_pb_spec spec_DUAL_GNSS={fields_DUAL_GNSS,20,0};
static const wire_pb_field fields_TIME_DIAG[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,0,8,2,0},
{NULL,allowed_1,0,0,0,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
};
static const wire_pb_spec spec_TIME_DIAG={fields_TIME_DIAG,21,0};
static const wire_pb_field fields_CLOCK_REF[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,16,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,4,0,0,0},
{NULL,allowed_6,0,0,0,32,1,0},
{NULL,NULL,0,0,1,64,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,1,32,0,0},
{NULL,allowed_7,0,0,1,16,4,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,allowed_5,0,0,0,8,4,0},
{NULL,allowed_8,0,0,0,8,5,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,1,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
};
static const wire_pb_spec spec_CLOCK_REF={fields_CLOCK_REF,30,0};
static const wire_pb_field fields_TIMED_STATE[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,4,0,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,0,64,0,0},
{&spec_InputTime,NULL,0,0,7,0,0,0},
{&spec_InputTime,NULL,0,0,7,0,0,0},
{&spec_InputTime,NULL,0,0,7,0,0,0},
{&spec_InputTime,NULL,0,0,7,0,0,0},
};
static const wire_pb_spec spec_TIMED_STATE={fields_TIMED_STATE,25,0};
static const wire_pb_field fields_GNSS_CONFIG_AUDIT[]={
{NULL,allowed_9,0,0,0,16,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_2,0,0,0,8,8,0},
{NULL,allowed_10,0,0,0,8,6,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,63,0,0,8,0,1},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
};
static const wire_pb_spec spec_GNSS_CONFIG_AUDIT={fields_GNSS_CONFIG_AUDIT,12,0};
static const wire_pb_field fields_HEADING_DIAG[]={
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,16,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
};
static const wire_pb_spec spec_HEADING_DIAG={fields_HEADING_DIAG,28,0};
static const wire_pb_spec spec_PROBE_REQ={NULL,0,0};
static const wire_pb_field fields_PROBE_REPLY[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,NULL,0,0,4,0,0,0},
{NULL,NULL,200000,0,0,32,0,1},
};
static const wire_pb_spec spec_PROBE_REPLY={fields_PROBE_REPLY,3,1};
static const wire_pb_field fields_COARSE_UTC_SEED[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,NULL,0,0,4,0,0,0},
{NULL,NULL,999999999,0,0,32,0,1},
};
static const wire_pb_spec spec_COARSE_UTC_SEED={fields_COARSE_UTC_SEED,3,2};
static const wire_pb_field fields_GNSS_RELAY_OPEN[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,NULL,0,0,5,5,0,0},
{NULL,NULL,0,0,0,32,0,0},
};
static const wire_pb_spec spec_GNSS_RELAY_OPEN={fields_GNSS_RELAY_OPEN,3,0};
static const wire_pb_field fields_GNSS_RTCM_FRAGMENT[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,1028,0,0,16,0,1},
{NULL,NULL,1029,6,0,16,0,1},
{NULL,NULL,1000,1,0,16,0,1},
{NULL,NULL,1,0,9,64,0,0},
};
static const wire_pb_spec spec_GNSS_RTCM_FRAGMENT={fields_GNSS_RTCM_FRAGMENT,6,3};
static const wire_pb_field fields_GNSS_RELAY_ACK[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,1029,0,0,16,0,1},
{NULL,allowed_11,0,0,0,8,2,0},
{NULL,allowed_12,0,0,0,8,7,0},
{NULL,allowed_13,0,0,0,8,14,0},
};
static const wire_pb_spec spec_GNSS_RELAY_ACK={fields_GNSS_RELAY_ACK,6,0};
static const wire_pb_field fields_GNSS_GGA[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_9,0,0,0,16,2,0},
{NULL,NULL,0,0,5,5,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,604799999,0,0,32,0,1},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,1500,0,0,16,0,1},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,NULL,0,0,9,128,0,0},
};
static const wire_pb_spec spec_GNSS_GGA={fields_GNSS_GGA,11,4};
static const wire_pb_field fields_GNSS_RELAY_STATUS[]={
{NULL,allowed_9,0,0,0,16,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,5,5,0,0},
{NULL,allowed_3,0,0,0,8,3,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_3,0,0,0,8,3,0},
{NULL,allowed_13,0,0,0,8,14,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
};
static const wire_pb_spec spec_GNSS_RELAY_STATUS={fields_GNSS_RELAY_STATUS,14,0};
static const wire_pb_field fields_GNSS_RELAY_CLOSE[]={
{NULL,NULL,0,0,5,16,0,0},
};
static const wire_pb_spec spec_GNSS_RELAY_CLOSE={fields_GNSS_RELAY_CLOSE,1,0};
static const wire_pb_field fields_GNSS_PVT[]={
{NULL,allowed_9,0,0,0,16,2,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,604799999,0,0,32,0,1},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,3,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_5,0,0,0,8,4,0},
{NULL,NULL,0,0,0,8,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
};
static const wire_pb_spec spec_GNSS_PVT={fields_GNSS_PVT,24,0};
static const wire_pb_field fields_RAW_IMU[]={
{NULL,allowed_14,0,0,0,16,1,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
};
static const wire_pb_spec spec_RAW_IMU={fields_RAW_IMU,14,0};
static const wire_pb_field fields_RAW_WHEEL[]={
{NULL,allowed_15,0,0,0,16,1,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
};
static const wire_pb_spec spec_RAW_WHEEL={fields_RAW_WHEEL,19,0};
static const wire_pb_field fields_RAW_MAG[]={
{NULL,allowed_14,0,0,0,16,1,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,64,0,0},
{NULL,NULL,0,0,0,32,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,NULL,0,0,2,1,0,0},
{NULL,allowed_1,0,0,8,8,2,0},
{NULL,allowed_1,0,0,8,8,2,0},
};
static const wire_pb_spec spec_RAW_MAG={fields_RAW_MAG,11,0};
static const wire_pb_field fields_BOOT_ENTER_REQ[]={
{NULL,NULL,0,0,5,16,0,0},
};
static const wire_pb_spec spec_BOOT_ENTER_REQ={fields_BOOT_ENTER_REQ,1,0};
static const wire_pb_field fields_BOOT_ENTER_ACK[]={
{NULL,NULL,0,0,5,16,0,0},
{NULL,allowed_16,0,0,0,8,1,0},
};
static const wire_pb_spec spec_BOOT_ENTER_ACK={fields_BOOT_ENTER_ACK,2,0};
int wire_pb_admit(uint8_t kind,const uint8_t *in,size_t n) {
 if(n>732)return 0;
 switch(kind) {
 case 1:return n<=105U && wire_pb_scan(&spec_HELLO,in,n,0);
 case 2:return n<=97U && wire_pb_scan(&spec_LOCALIZATION,in,n,0);
 case 3:return n<=45U && wire_pb_scan(&spec_HEADING_FUSION,in,n,0);
 case 4:return n<=101U && wire_pb_scan(&spec_WHEEL,in,n,0);
 case 5:return n<=243U && wire_pb_scan(&spec_NAV_DIAG,in,n,0);
 case 6:return n<=177U && wire_pb_scan(&spec_RUNTIME_DIAG,in,n,0);
 case 7:return n<=89U && wire_pb_scan(&spec_F9P_DIAG,in,n,0);
 case 8:return n<=48U && wire_pb_scan(&spec_RTK_DIAG,in,n,0);
 case 9:return n<=103U && wire_pb_scan(&spec_DUAL_GNSS,in,n,0);
 case 10:return n<=101U && wire_pb_scan(&spec_TIME_DIAG,in,n,0);
 case 12:return n<=195U && wire_pb_scan(&spec_CLOCK_REF,in,n,0);
 case 13:return n<=478U && wire_pb_scan(&spec_TIMED_STATE,in,n,0);
 case 14:return n<=56U && wire_pb_scan(&spec_GNSS_CONFIG_AUDIT,in,n,0);
 case 15:return n<=184U && wire_pb_scan(&spec_HEADING_DIAG,in,n,0);
 case 240:return n<=0U && wire_pb_scan(&spec_PROBE_REQ,in,n,0);
 case 241:return n<=31U && wire_pb_scan(&spec_PROBE_REPLY,in,n,0);
 case 242:return n<=33U && wire_pb_scan(&spec_COARSE_UTC_SEED,in,n,0);
 case 243:return n<=31U && wire_pb_scan(&spec_GNSS_RELAY_OPEN,in,n,0);
 case 244:return n<=99U && wire_pb_scan(&spec_GNSS_RTCM_FRAGMENT,in,n,0);
 case 245:return n<=33U && wire_pb_scan(&spec_GNSS_RELAY_ACK,in,n,0);
 case 246:return n<=198U && wire_pb_scan(&spec_GNSS_GGA,in,n,0);
 case 247:return n<=63U && wire_pb_scan(&spec_GNSS_RELAY_STATUS,in,n,0);
 case 248:return n<=18U && wire_pb_scan(&spec_GNSS_RELAY_CLOSE,in,n,0);
 case 16:return n<=132U && wire_pb_scan(&spec_GNSS_PVT,in,n,0);
 case 17:return n<=76U && wire_pb_scan(&spec_RAW_IMU,in,n,0);
 case 18:return n<=112U && wire_pb_scan(&spec_RAW_WHEEL,in,n,0);
 case 19:return n<=61U && wire_pb_scan(&spec_RAW_MAG,in,n,0);
 case 249:return n<=18U && wire_pb_scan(&spec_BOOT_ENTER_REQ,in,n,0);
 case 250:return n<=20U && wire_pb_scan(&spec_BOOT_ENTER_ACK,in,n,0);
 default:return 0;
 }
}
static int encode_HELLO(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=91U || (!in && n) || (!out && cap))return 0;
 h743_v3_HELLO p=h743_v3_HELLO_init_zero;
 (void)in;
 if(wire_pb_le(in+0,1)>1)return 0;
 p.boot_valid=wire_pb_le(in+0,1);
 memcpy(p.device_uid,in+1,12);
 size_t length_13=0;
 while(length_13<64 && in[13+length_13])++length_13;
 if(!length_13 || length_13>63)return 0;
 for(size_t i=length_13;i<64;++i)if(in[13+i])return 0;
 p.build.size=(pb_size_t)length_13;memcpy(p.build.bytes,in+13,length_13);
 p.uart_baud=wire_pb_le(in+77,4);
 p.tick_hz=wire_pb_le(in+81,4);
 p.capabilities=wire_pb_le(in+85,4);
 p.clock_provenance=wire_pb_le(in+89,1);
 p.init_status=wire_pb_le(in+90,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_HELLO_fields,&p) || !wire_pb_admit(1,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_HELLO(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<91U || (!out && cap))return 0;
 h743_v3_HELLO p=h743_v3_HELLO_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_HELLO_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.boot_valid,1);
 memcpy(out+1,p.device_uid,12);
 memset(out+13,0,64);memcpy(out+13,p.build.bytes,p.build.size);
 wire_pb_put(out+77,(uint64_t)p.uart_baud,4);
 wire_pb_put(out+81,(uint64_t)p.tick_hz,4);
 wire_pb_put(out+85,(uint64_t)p.capabilities,4);
 wire_pb_put(out+89,(uint64_t)p.clock_provenance,1);
 wire_pb_put(out+90,(uint64_t)p.init_status,1);
 *written=91;return 1;
}
static int encode_LOCALIZATION(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=64U || (!in && n) || (!out && cap))return 0;
 h743_v3_LOCALIZATION p=h743_v3_LOCALIZATION_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 { uint64_t bits=(uint64_t)wire_pb_le(in+4,8);memcpy(&p.lat,&bits,8); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+12,8);memcpy(&p.lon,&bits,8); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+20,4);memcpy(&p.x,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+24,4);memcpy(&p.y,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+28,4);memcpy(&p.alt,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+32,4);memcpy(&p.heading,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+36,4);memcpy(&p.speed,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+40,4);memcpy(&p.accuracy,&bits,4); }
 p.mode=(h743_v3_Wire_mode)wire_pb_le(in+44,1);
 if(wire_pb_le(in+45,1)>1)return 0;
 p.valid=wire_pb_le(in+45,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+46,4);memcpy(&p.dual_heading,&bits,4); }
 if(wire_pb_le(in+50,1)>1)return 0;
 p.dual_valid=wire_pb_le(in+50,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+51,4);memcpy(&p.fused_heading,&bits,4); }
 p.coord=(h743_v3_Wire_coord)wire_pb_le(in+55,1);
 if(wire_pb_le(in+56,1)>1)return 0;
 p.position_valid=wire_pb_le(in+56,1);
 if(wire_pb_le(in+57,1)>1)return 0;
 p.speed_valid=wire_pb_le(in+57,1);
 if(wire_pb_le(in+58,1)>1)return 0;
 p.wheel_valid=wire_pb_le(in+58,1);
 p.wheel_source=(h743_v3_Wire_wheel_source)wire_pb_le(in+59,1);
 if(wire_pb_le(in+60,1)>1)return 0;
 p.heading_valid=wire_pb_le(in+60,1);
 if(wire_pb_le(in+61,1)>1)return 0;
 p.fused_heading_valid=wire_pb_le(in+61,1);
 if(wire_pb_le(in+62,1)>1)return 0;
 p.absolute_position_valid=wire_pb_le(in+62,1);
 p.rtk_status=wire_pb_le(in+63,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_LOCALIZATION_fields,&p) || !wire_pb_admit(2,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_LOCALIZATION(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<64U || (!out && cap))return 0;
 h743_v3_LOCALIZATION p=h743_v3_LOCALIZATION_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_LOCALIZATION_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 { uint64_t bits;memcpy(&bits,&p.lat,8);wire_pb_put(out+4,bits,8); }
 { uint64_t bits;memcpy(&bits,&p.lon,8);wire_pb_put(out+12,bits,8); }
 { uint32_t bits;memcpy(&bits,&p.x,4);wire_pb_put(out+20,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.y,4);wire_pb_put(out+24,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.alt,4);wire_pb_put(out+28,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.heading,4);wire_pb_put(out+32,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.speed,4);wire_pb_put(out+36,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.accuracy,4);wire_pb_put(out+40,bits,4); }
 wire_pb_put(out+44,(uint64_t)p.mode,1);
 wire_pb_put(out+45,(uint64_t)p.valid,1);
 { uint32_t bits;memcpy(&bits,&p.dual_heading,4);wire_pb_put(out+46,bits,4); }
 wire_pb_put(out+50,(uint64_t)p.dual_valid,1);
 { uint32_t bits;memcpy(&bits,&p.fused_heading,4);wire_pb_put(out+51,bits,4); }
 wire_pb_put(out+55,(uint64_t)p.coord,1);
 wire_pb_put(out+56,(uint64_t)p.position_valid,1);
 wire_pb_put(out+57,(uint64_t)p.speed_valid,1);
 wire_pb_put(out+58,(uint64_t)p.wheel_valid,1);
 wire_pb_put(out+59,(uint64_t)p.wheel_source,1);
 wire_pb_put(out+60,(uint64_t)p.heading_valid,1);
 wire_pb_put(out+61,(uint64_t)p.fused_heading_valid,1);
 wire_pb_put(out+62,(uint64_t)p.absolute_position_valid,1);
 wire_pb_put(out+63,(uint64_t)p.rtk_status,1);
 *written=64;return 1;
}
static int encode_HEADING_FUSION(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=31U || (!in && n) || (!out && cap))return 0;
 h743_v3_HEADING_FUSION p=h743_v3_HEADING_FUSION_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 p.seq=wire_pb_le(in+4,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+8,4);memcpy(&p.imu,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+12,4);memcpy(&p.dual,&bits,4); }
 if(wire_pb_le(in+16,1)>1)return 0;
 p.dual_valid=wire_pb_le(in+16,1);
 p.dual_carr=wire_pb_le(in+17,1);
 p.dual_age=wire_pb_le(in+18,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+22,4);memcpy(&p.error,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+26,4);memcpy(&p.fused,&bits,4); }
 p.source=(h743_v3_Wire_heading_source)wire_pb_le(in+30,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_HEADING_FUSION_fields,&p) || !wire_pb_admit(3,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_HEADING_FUSION(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<31U || (!out && cap))return 0;
 h743_v3_HEADING_FUSION p=h743_v3_HEADING_FUSION_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_HEADING_FUSION_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 wire_pb_put(out+4,(uint64_t)p.seq,4);
 { uint32_t bits;memcpy(&bits,&p.imu,4);wire_pb_put(out+8,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.dual,4);wire_pb_put(out+12,bits,4); }
 wire_pb_put(out+16,(uint64_t)p.dual_valid,1);
 wire_pb_put(out+17,(uint64_t)p.dual_carr,1);
 wire_pb_put(out+18,(uint64_t)p.dual_age,4);
 { uint32_t bits;memcpy(&bits,&p.error,4);wire_pb_put(out+22,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.fused,4);wire_pb_put(out+26,bits,4); }
 wire_pb_put(out+30,(uint64_t)p.source,1);
 *written=31;return 1;
}
static int encode_WHEEL(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=63U || (!in && n) || (!out && cap))return 0;
 h743_v3_WHEEL p=h743_v3_WHEEL_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 p.seq=wire_pb_le(in+4,4);
 p.selected_ts=wire_pb_le(in+8,4);
 p.selected_age=wire_pb_le(in+12,4);
 if(wire_pb_le(in+16,1)>1)return 0;
 p.selected_valid=wire_pb_le(in+16,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+17,4);memcpy(&p.FL,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+21,4);memcpy(&p.FR,&bits,4); }
 if(wire_pb_le(in+25,1)>1)return 0;
 p.FL_VALID=wire_pb_le(in+25,1);
 if(wire_pb_le(in+26,1)>1)return 0;
 p.FR_VALID=wire_pb_le(in+26,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+27,4);memcpy(&p.PHYSICAL,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+31,4);memcpy(&p.CAN,&bits,4); }
 if(wire_pb_le(in+35,1)>1)return 0;
 p.CAN_VALID=wire_pb_le(in+35,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+36,4);memcpy(&p.GNSS_SPEED,&bits,4); }
 if(wire_pb_le(in+40,1)>1)return 0;
 p.GNSS_SPEED_VALID=wire_pb_le(in+40,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+41,4);memcpy(&p.OUT,&bits,4); }
 p.SRC=(h743_v3_Wire_wheel_source)wire_pb_le(in+45,1);
 if(wire_pb_le(in+46,1)>1)return 0;
 p.SINGLE=wire_pb_le(in+46,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+47,4);memcpy(&p.LR_DELTA,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+51,4);memcpy(&p.LR_RATIO,&bits,4); }
 if(wire_pb_le(in+55,1)>1)return 0;
 p.LR_MISMATCH=wire_pb_le(in+55,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+56,4);memcpy(&p.PC_DELTA,&bits,4); }
 if(wire_pb_le(in+60,1)>1)return 0;
 p.PC_MISMATCH=wire_pb_le(in+60,1);
 if(wire_pb_le(in+61,1)>1)return 0;
 p.SLIP_SUSPECTED=wire_pb_le(in+61,1);
 p.SLIP_REASON=wire_pb_le(in+62,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_WHEEL_fields,&p) || !wire_pb_admit(4,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_WHEEL(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<63U || (!out && cap))return 0;
 h743_v3_WHEEL p=h743_v3_WHEEL_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_WHEEL_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 wire_pb_put(out+4,(uint64_t)p.seq,4);
 wire_pb_put(out+8,(uint64_t)p.selected_ts,4);
 wire_pb_put(out+12,(uint64_t)p.selected_age,4);
 wire_pb_put(out+16,(uint64_t)p.selected_valid,1);
 { uint32_t bits;memcpy(&bits,&p.FL,4);wire_pb_put(out+17,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.FR,4);wire_pb_put(out+21,bits,4); }
 wire_pb_put(out+25,(uint64_t)p.FL_VALID,1);
 wire_pb_put(out+26,(uint64_t)p.FR_VALID,1);
 { uint32_t bits;memcpy(&bits,&p.PHYSICAL,4);wire_pb_put(out+27,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.CAN,4);wire_pb_put(out+31,bits,4); }
 wire_pb_put(out+35,(uint64_t)p.CAN_VALID,1);
 { uint32_t bits;memcpy(&bits,&p.GNSS_SPEED,4);wire_pb_put(out+36,bits,4); }
 wire_pb_put(out+40,(uint64_t)p.GNSS_SPEED_VALID,1);
 { uint32_t bits;memcpy(&bits,&p.OUT,4);wire_pb_put(out+41,bits,4); }
 wire_pb_put(out+45,(uint64_t)p.SRC,1);
 wire_pb_put(out+46,(uint64_t)p.SINGLE,1);
 { uint32_t bits;memcpy(&bits,&p.LR_DELTA,4);wire_pb_put(out+47,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.LR_RATIO,4);wire_pb_put(out+51,bits,4); }
 wire_pb_put(out+55,(uint64_t)p.LR_MISMATCH,1);
 { uint32_t bits;memcpy(&bits,&p.PC_DELTA,4);wire_pb_put(out+56,bits,4); }
 wire_pb_put(out+60,(uint64_t)p.PC_MISMATCH,1);
 wire_pb_put(out+61,(uint64_t)p.SLIP_SUSPECTED,1);
 wire_pb_put(out+62,(uint64_t)p.SLIP_REASON,1);
 *written=63;return 1;
}
static int encode_NAV_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=134U || (!in && n) || (!out && cap))return 0;
 h743_v3_NAV_DIAG p=h743_v3_NAV_DIAG_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 p.source=wire_pb_le(in+4,1);
 if(wire_pb_le(in+5,1)>1)return 0;
 p.dr=wire_pb_le(in+5,1);
 if(wire_pb_le(in+6,1)>1)return 0;
 p.continuous=wire_pb_le(in+6,1);
 if(wire_pb_le(in+7,1)>1)return 0;
 p.aligned=wire_pb_le(in+7,1);
 p.alignment_source=wire_pb_le(in+8,1);
 p.estimate_flags=wire_pb_le(in+9,1);
 if(wire_pb_le(in+10,1)>1)return 0;
 p.heading_reliable=wire_pb_le(in+10,1);
 if(wire_pb_le(in+11,1)>1)return 0;
 p.accuracy_current=wire_pb_le(in+11,1);
 if(wire_pb_le(in+12,1)>1)return 0;
 p.stationary=wire_pb_le(in+12,1);
 if(wire_pb_le(in+13,1)>1)return 0;
 p.static_hold=wire_pb_le(in+13,1);
 if(wire_pb_le(in+14,1)>1)return 0;
 p.static_degraded=wire_pb_le(in+14,1);
 p.drift_reject=wire_pb_le(in+15,1);
 if(wire_pb_le(in+16,1)>1)return 0;
 p.origin_valid=wire_pb_le(in+16,1);
 { uint64_t bits=(uint64_t)wire_pb_le(in+17,8);memcpy(&p.origin_lat,&bits,8); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+25,8);memcpy(&p.origin_lon,&bits,8); }
 p.dr_age=wire_pb_le(in+33,4);
 p.aiding_age=wire_pb_le(in+37,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+41,4);memcpy(&p.dr_distance,&bits,4); }
 if(wire_pb_le(in+45,1)>1)return 0;
 p.limit=wire_pb_le(in+45,1);
 p.recovery=wire_pb_le(in+46,1);
 p.gnss_reject=wire_pb_le(in+47,4);
 p.heading_reject=wire_pb_le(in+51,4);
 p.time_gap=wire_pb_le(in+55,4);
 p.reanchors=wire_pb_le(in+59,4);
 p.debug_mask=wire_pb_le(in+63,4);
 p.imu_age=wire_pb_le(in+67,4);
 p.gnss_a_age=wire_pb_le(in+71,4);
 p.gnss_b_age=wire_pb_le(in+75,4);
 p.wheel_age=wire_pb_le(in+79,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+83,4);memcpy(&p.gnss_hacc_limit,&bits,4); }
 p.fusion_policy=wire_pb_le(in+87,1);
 p.aid_level=wire_pb_le(in+88,1);
 p.aid_target=wire_pb_le(in+89,1);
 p.aid_interval=wire_pb_le(in+90,4);
 p.corrections=wire_pb_le(in+94,4);
 p.imu_reject=wire_pb_le(in+98,4);
 if(wire_pb_le(in+102,1)>1)return 0;
 p.static_yaw_hold=wire_pb_le(in+102,1);
 if(wire_pb_le(in+103,1)>1)return 0;
 p.wheel_slip=wire_pb_le(in+103,1);
 if(wire_pb_le(in+104,1)>1)return 0;
 p.wheel_dir_fault=wire_pb_le(in+104,1);
 p.imu_raw_age=wire_pb_le(in+105,4);
 p.imu_crc=wire_pb_le(in+109,4);
 p.imu_timeout=wire_pb_le(in+113,4);
 p.heading_aid_age=wire_pb_le(in+117,4);
 p.heading_recovery=wire_pb_le(in+121,1);
 { uint32_t bits=(uint32_t)wire_pb_le(in+122,4);memcpy(&p.dual_acc,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+126,4);memcpy(&p.imu_yaw_bias,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+130,4);memcpy(&p.manual_yaw_err,&bits,4); }
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_NAV_DIAG_fields,&p) || !wire_pb_admit(5,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_NAV_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<134U || (!out && cap))return 0;
 h743_v3_NAV_DIAG p=h743_v3_NAV_DIAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_NAV_DIAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 wire_pb_put(out+4,(uint64_t)p.source,1);
 wire_pb_put(out+5,(uint64_t)p.dr,1);
 wire_pb_put(out+6,(uint64_t)p.continuous,1);
 wire_pb_put(out+7,(uint64_t)p.aligned,1);
 wire_pb_put(out+8,(uint64_t)p.alignment_source,1);
 wire_pb_put(out+9,(uint64_t)p.estimate_flags,1);
 wire_pb_put(out+10,(uint64_t)p.heading_reliable,1);
 wire_pb_put(out+11,(uint64_t)p.accuracy_current,1);
 wire_pb_put(out+12,(uint64_t)p.stationary,1);
 wire_pb_put(out+13,(uint64_t)p.static_hold,1);
 wire_pb_put(out+14,(uint64_t)p.static_degraded,1);
 wire_pb_put(out+15,(uint64_t)p.drift_reject,1);
 wire_pb_put(out+16,(uint64_t)p.origin_valid,1);
 { uint64_t bits;memcpy(&bits,&p.origin_lat,8);wire_pb_put(out+17,bits,8); }
 { uint64_t bits;memcpy(&bits,&p.origin_lon,8);wire_pb_put(out+25,bits,8); }
 wire_pb_put(out+33,(uint64_t)p.dr_age,4);
 wire_pb_put(out+37,(uint64_t)p.aiding_age,4);
 { uint32_t bits;memcpy(&bits,&p.dr_distance,4);wire_pb_put(out+41,bits,4); }
 wire_pb_put(out+45,(uint64_t)p.limit,1);
 wire_pb_put(out+46,(uint64_t)p.recovery,1);
 wire_pb_put(out+47,(uint64_t)p.gnss_reject,4);
 wire_pb_put(out+51,(uint64_t)p.heading_reject,4);
 wire_pb_put(out+55,(uint64_t)p.time_gap,4);
 wire_pb_put(out+59,(uint64_t)p.reanchors,4);
 wire_pb_put(out+63,(uint64_t)p.debug_mask,4);
 wire_pb_put(out+67,(uint64_t)p.imu_age,4);
 wire_pb_put(out+71,(uint64_t)p.gnss_a_age,4);
 wire_pb_put(out+75,(uint64_t)p.gnss_b_age,4);
 wire_pb_put(out+79,(uint64_t)p.wheel_age,4);
 { uint32_t bits;memcpy(&bits,&p.gnss_hacc_limit,4);wire_pb_put(out+83,bits,4); }
 wire_pb_put(out+87,(uint64_t)p.fusion_policy,1);
 wire_pb_put(out+88,(uint64_t)p.aid_level,1);
 wire_pb_put(out+89,(uint64_t)p.aid_target,1);
 wire_pb_put(out+90,(uint64_t)p.aid_interval,4);
 wire_pb_put(out+94,(uint64_t)p.corrections,4);
 wire_pb_put(out+98,(uint64_t)p.imu_reject,4);
 wire_pb_put(out+102,(uint64_t)p.static_yaw_hold,1);
 wire_pb_put(out+103,(uint64_t)p.wheel_slip,1);
 wire_pb_put(out+104,(uint64_t)p.wheel_dir_fault,1);
 wire_pb_put(out+105,(uint64_t)p.imu_raw_age,4);
 wire_pb_put(out+109,(uint64_t)p.imu_crc,4);
 wire_pb_put(out+113,(uint64_t)p.imu_timeout,4);
 wire_pb_put(out+117,(uint64_t)p.heading_aid_age,4);
 wire_pb_put(out+121,(uint64_t)p.heading_recovery,1);
 { uint32_t bits;memcpy(&bits,&p.dual_acc,4);wire_pb_put(out+122,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.imu_yaw_bias,4);wire_pb_put(out+126,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.manual_yaw_err,4);wire_pb_put(out+130,bits,4); }
 *written=134;return 1;
}
static int encode_RUNTIME_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=134U || (!in && n) || (!out && cap))return 0;
 h743_v3_RUNTIME_DIAG p=h743_v3_RUNTIME_DIAG_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 p.protocol=wire_pb_le(in+4,1);
 size_t length_5=0;
 while(length_5<64 && in[5+length_5])++length_5;
 if(!length_5 || length_5>63)return 0;
 for(size_t i=length_5;i<64;++i)if(in[5+i])return 0;
 p.build.size=(pb_size_t)length_5;memcpy(p.build.bytes,in+5,length_5);
 p.tx_ok=wire_pb_le(in+69,4);
 p.tx_full=wire_pb_le(in+73,4);
 p.tx_stale=wire_pb_le(in+77,4);
 p.tx_rate=wire_pb_le(in+81,4);
 p.tx_invalid=wire_pb_le(in+85,4);
 p.tx_error=wire_pb_le(in+89,4);
 p.tx_age_max=wire_pb_le(in+93,4);
 p.fusion_skip=wire_pb_le(in+97,4);
 p.wheel_skip=wire_pb_le(in+101,4);
 p.loc_skip=wire_pb_le(in+105,4);
 p.report_skip=wire_pb_le(in+109,4);
 p.rx_budget=wire_pb_le(in+113,4);
 p.rx_overrun=wire_pb_le(in+117,4);
 p.loop_us_max=wire_pb_le(in+121,4);
 p.fusion_us_max=wire_pb_le(in+125,4);
 p.dwt_invalid=wire_pb_le(in+129,4);
 if(wire_pb_le(in+133,1)>1)return 0;
 p.debug_build=wire_pb_le(in+133,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_RUNTIME_DIAG_fields,&p) || !wire_pb_admit(6,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_RUNTIME_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<134U || (!out && cap))return 0;
 h743_v3_RUNTIME_DIAG p=h743_v3_RUNTIME_DIAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_RUNTIME_DIAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 wire_pb_put(out+4,(uint64_t)p.protocol,1);
 memset(out+5,0,64);memcpy(out+5,p.build.bytes,p.build.size);
 wire_pb_put(out+69,(uint64_t)p.tx_ok,4);
 wire_pb_put(out+73,(uint64_t)p.tx_full,4);
 wire_pb_put(out+77,(uint64_t)p.tx_stale,4);
 wire_pb_put(out+81,(uint64_t)p.tx_rate,4);
 wire_pb_put(out+85,(uint64_t)p.tx_invalid,4);
 wire_pb_put(out+89,(uint64_t)p.tx_error,4);
 wire_pb_put(out+93,(uint64_t)p.tx_age_max,4);
 wire_pb_put(out+97,(uint64_t)p.fusion_skip,4);
 wire_pb_put(out+101,(uint64_t)p.wheel_skip,4);
 wire_pb_put(out+105,(uint64_t)p.loc_skip,4);
 wire_pb_put(out+109,(uint64_t)p.report_skip,4);
 wire_pb_put(out+113,(uint64_t)p.rx_budget,4);
 wire_pb_put(out+117,(uint64_t)p.rx_overrun,4);
 wire_pb_put(out+121,(uint64_t)p.loop_us_max,4);
 wire_pb_put(out+125,(uint64_t)p.fusion_us_max,4);
 wire_pb_put(out+129,(uint64_t)p.dwt_invalid,4);
 wire_pb_put(out+133,(uint64_t)p.debug_build,1);
 *written=134;return 1;
}
static int encode_F9P_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=58U || (!in && n) || (!out && cap))return 0;
 h743_v3_F9P_DIAG p=h743_v3_F9P_DIAG_init_zero;
 (void)in;
 p.A_BYTES=wire_pb_le(in+0,4);
 p.A_PVT=wire_pb_le(in+4,4);
 p.A_ERR=wire_pb_le(in+8,4);
 p.A_RESTART=wire_pb_le(in+12,4);
 p.A_AGE=wire_pb_le(in+16,4);
 p.A_PVT_AGE=wire_pb_le(in+20,4);
 p.B_BYTES=wire_pb_le(in+24,4);
 p.B_PVT=wire_pb_le(in+28,4);
 p.B_ERR=wire_pb_le(in+32,4);
 p.B_RESTART=wire_pb_le(in+36,4);
 p.B_AGE=wire_pb_le(in+40,4);
 p.B_PVT_AGE=wire_pb_le(in+44,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+48,4);memcpy(&p.A_HACC,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+52,4);memcpy(&p.B_HACC,&bits,4); }
 p.A_SV=wire_pb_le(in+56,1);
 p.B_SV=wire_pb_le(in+57,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_F9P_DIAG_fields,&p) || !wire_pb_admit(7,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_F9P_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<58U || (!out && cap))return 0;
 h743_v3_F9P_DIAG p=h743_v3_F9P_DIAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_F9P_DIAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.A_BYTES,4);
 wire_pb_put(out+4,(uint64_t)p.A_PVT,4);
 wire_pb_put(out+8,(uint64_t)p.A_ERR,4);
 wire_pb_put(out+12,(uint64_t)p.A_RESTART,4);
 wire_pb_put(out+16,(uint64_t)p.A_AGE,4);
 wire_pb_put(out+20,(uint64_t)p.A_PVT_AGE,4);
 wire_pb_put(out+24,(uint64_t)p.B_BYTES,4);
 wire_pb_put(out+28,(uint64_t)p.B_PVT,4);
 wire_pb_put(out+32,(uint64_t)p.B_ERR,4);
 wire_pb_put(out+36,(uint64_t)p.B_RESTART,4);
 wire_pb_put(out+40,(uint64_t)p.B_AGE,4);
 wire_pb_put(out+44,(uint64_t)p.B_PVT_AGE,4);
 { uint32_t bits;memcpy(&bits,&p.A_HACC,4);wire_pb_put(out+48,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.B_HACC,4);wire_pb_put(out+52,bits,4); }
 wire_pb_put(out+56,(uint64_t)p.A_SV,1);
 wire_pb_put(out+57,(uint64_t)p.B_SV,1);
 *written=58;return 1;
}
static int encode_RTK_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=26U || (!in && n) || (!out && cap))return 0;
 h743_v3_RTK_DIAG p=h743_v3_RTK_DIAG_init_zero;
 (void)in;
 p.A_pvt=wire_pb_le(in+0,4);
 p.A_fix=wire_pb_le(in+4,1);
 if(wire_pb_le(in+5,1)>1)return 0;
 p.A_ok=wire_pb_le(in+5,1);
 if(wire_pb_le(in+6,1)>1)return 0;
 p.A_diff=wire_pb_le(in+6,1);
 p.A_carr=wire_pb_le(in+7,1);
 p.A_state=(h743_v3_Wire_rtk_state)wire_pb_le(in+8,1);
 p.A_age=wire_pb_le(in+9,4);
 p.B_pvt=wire_pb_le(in+13,4);
 p.B_fix=wire_pb_le(in+17,1);
 if(wire_pb_le(in+18,1)>1)return 0;
 p.B_ok=wire_pb_le(in+18,1);
 if(wire_pb_le(in+19,1)>1)return 0;
 p.B_diff=wire_pb_le(in+19,1);
 p.B_carr=wire_pb_le(in+20,1);
 p.B_state=(h743_v3_Wire_rtk_state)wire_pb_le(in+21,1);
 p.B_age=wire_pb_le(in+22,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_RTK_DIAG_fields,&p) || !wire_pb_admit(8,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_RTK_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<26U || (!out && cap))return 0;
 h743_v3_RTK_DIAG p=h743_v3_RTK_DIAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_RTK_DIAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.A_pvt,4);
 wire_pb_put(out+4,(uint64_t)p.A_fix,1);
 wire_pb_put(out+5,(uint64_t)p.A_ok,1);
 wire_pb_put(out+6,(uint64_t)p.A_diff,1);
 wire_pb_put(out+7,(uint64_t)p.A_carr,1);
 wire_pb_put(out+8,(uint64_t)p.A_state,1);
 wire_pb_put(out+9,(uint64_t)p.A_age,4);
 wire_pb_put(out+13,(uint64_t)p.B_pvt,4);
 wire_pb_put(out+17,(uint64_t)p.B_fix,1);
 wire_pb_put(out+18,(uint64_t)p.B_ok,1);
 wire_pb_put(out+19,(uint64_t)p.B_diff,1);
 wire_pb_put(out+20,(uint64_t)p.B_carr,1);
 wire_pb_put(out+21,(uint64_t)p.B_state,1);
 wire_pb_put(out+22,(uint64_t)p.B_age,4);
 *written=26;return 1;
}
static int encode_DUAL_GNSS(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=62U || (!in && n) || (!out && cap))return 0;
 h743_v3_DUAL_GNSS p=h743_v3_DUAL_GNSS_init_zero;
 (void)in;
 p.count=wire_pb_le(in+0,4);
 p.valid_count=wire_pb_le(in+4,4);
 if(wire_pb_le(in+8,1)>1)return 0;
 p.current_rel_valid=wire_pb_le(in+8,1);
 if(wire_pb_le(in+9,1)>1)return 0;
 p.current_heading_valid=wire_pb_le(in+9,1);
 if(wire_pb_le(in+10,1)>1)return 0;
 p.current_is_moving=wire_pb_le(in+10,1);
 p.current_carr=wire_pb_le(in+11,1);
 p.baseline_mm=wire_pb_le(in+12,4);
 p.rel_heading_1e5deg=wire_pb_signed(wire_pb_le(in+16,4),32);
 p.vehicle_heading_1e5deg=wire_pb_signed(wire_pb_le(in+20,4),32);
 p.last_valid_carr=wire_pb_le(in+24,1);
 p.age_ms=wire_pb_le(in+25,4);
 if(wire_pb_le(in+29,1)>1)return 0;
 p.fresh=wire_pb_le(in+29,1);
 p.raw_count=wire_pb_le(in+30,4);
 p.raw_flags=wire_pb_le(in+34,4);
 p.raw_baseline_mm=wire_pb_le(in+38,4);
 p.raw_rel_heading_1e5deg=wire_pb_signed(wire_pb_le(in+42,4),32);
 p.raw_acc_heading_1e5deg=wire_pb_le(in+46,4);
 p.raw_itow_ms=wire_pb_le(in+50,4);
 p.raw_age_ms=wire_pb_le(in+54,4);
 p.reject_reason=wire_pb_le(in+58,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_DUAL_GNSS_fields,&p) || !wire_pb_admit(9,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_DUAL_GNSS(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<62U || (!out && cap))return 0;
 h743_v3_DUAL_GNSS p=h743_v3_DUAL_GNSS_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_DUAL_GNSS_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.count,4);
 wire_pb_put(out+4,(uint64_t)p.valid_count,4);
 wire_pb_put(out+8,(uint64_t)p.current_rel_valid,1);
 wire_pb_put(out+9,(uint64_t)p.current_heading_valid,1);
 wire_pb_put(out+10,(uint64_t)p.current_is_moving,1);
 wire_pb_put(out+11,(uint64_t)p.current_carr,1);
 wire_pb_put(out+12,(uint64_t)p.baseline_mm,4);
 wire_pb_put(out+16,(uint64_t)p.rel_heading_1e5deg,4);
 wire_pb_put(out+20,(uint64_t)p.vehicle_heading_1e5deg,4);
 wire_pb_put(out+24,(uint64_t)p.last_valid_carr,1);
 wire_pb_put(out+25,(uint64_t)p.age_ms,4);
 wire_pb_put(out+29,(uint64_t)p.fresh,1);
 wire_pb_put(out+30,(uint64_t)p.raw_count,4);
 wire_pb_put(out+34,(uint64_t)p.raw_flags,4);
 wire_pb_put(out+38,(uint64_t)p.raw_baseline_mm,4);
 wire_pb_put(out+42,(uint64_t)p.raw_rel_heading_1e5deg,4);
 wire_pb_put(out+46,(uint64_t)p.raw_acc_heading_1e5deg,4);
 wire_pb_put(out+50,(uint64_t)p.raw_itow_ms,4);
 wire_pb_put(out+54,(uint64_t)p.raw_age_ms,4);
 wire_pb_put(out+58,(uint64_t)p.reject_reason,4);
 *written=62;return 1;
}
static int encode_TIME_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=60U || (!in && n) || (!out && cap))return 0;
 h743_v3_TIME_DIAG p=h743_v3_TIME_DIAG_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 p.pps_count=wire_pb_le(in+4,4);
 p.pps_tick_ms=wire_pb_le(in+8,4);
 p.pps_age_ms=wire_pb_le(in+12,4);
 p.period_ms=wire_pb_le(in+16,4);
 if(wire_pb_le(in+20,1)>1)return 0;
 p.period_valid=wire_pb_le(in+20,1);
 p.capture_mode=(h743_v3_Wire_capture_mode)wire_pb_le(in+21,1);
 p.source=(h743_v3_Wire_pps_source)wire_pb_le(in+22,1);
 if(wire_pb_le(in+23,1)>1)return 0;
 p.utc_valid=wire_pb_le(in+23,1);
 p.protocol=wire_pb_le(in+24,1);
 p.pps_capture_us=wire_pb_le(in+25,4);
 p.timer_hz=wire_pb_le(in+29,4);
 p.timer_now_us=wire_pb_le(in+33,4);
 p.period_us=wire_pb_le(in+37,4);
 if(wire_pb_le(in+41,1)>1)return 0;
 p.pps_seen=wire_pb_le(in+41,1);
 if(wire_pb_le(in+42,1)>1)return 0;
 p.pps_fresh=wire_pb_le(in+42,1);
 p.overcapture=wire_pb_le(in+43,4);
 p.period_reject=wire_pb_le(in+47,4);
 if(wire_pb_le(in+51,1)>1)return 0;
 p.timer_ready=wire_pb_le(in+51,1);
 p.init_count=wire_pb_le(in+52,4);
 p.pps_irq_delay_us=wire_pb_le(in+56,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_TIME_DIAG_fields,&p) || !wire_pb_admit(10,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_TIME_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<60U || (!out && cap))return 0;
 h743_v3_TIME_DIAG p=h743_v3_TIME_DIAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_TIME_DIAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 wire_pb_put(out+4,(uint64_t)p.pps_count,4);
 wire_pb_put(out+8,(uint64_t)p.pps_tick_ms,4);
 wire_pb_put(out+12,(uint64_t)p.pps_age_ms,4);
 wire_pb_put(out+16,(uint64_t)p.period_ms,4);
 wire_pb_put(out+20,(uint64_t)p.period_valid,1);
 wire_pb_put(out+21,(uint64_t)p.capture_mode,1);
 wire_pb_put(out+22,(uint64_t)p.source,1);
 wire_pb_put(out+23,(uint64_t)p.utc_valid,1);
 wire_pb_put(out+24,(uint64_t)p.protocol,1);
 wire_pb_put(out+25,(uint64_t)p.pps_capture_us,4);
 wire_pb_put(out+29,(uint64_t)p.timer_hz,4);
 wire_pb_put(out+33,(uint64_t)p.timer_now_us,4);
 wire_pb_put(out+37,(uint64_t)p.period_us,4);
 wire_pb_put(out+41,(uint64_t)p.pps_seen,1);
 wire_pb_put(out+42,(uint64_t)p.pps_fresh,1);
 wire_pb_put(out+43,(uint64_t)p.overcapture,4);
 wire_pb_put(out+47,(uint64_t)p.period_reject,4);
 wire_pb_put(out+51,(uint64_t)p.timer_ready,1);
 wire_pb_put(out+52,(uint64_t)p.init_count,4);
 wire_pb_put(out+56,(uint64_t)p.pps_irq_delay_us,4);
 *written=60;return 1;
}
static int encode_CLOCK_REF(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=125U || (!in && n) || (!out && cap))return 0;
 h743_v3_CLOCK_REF p=h743_v3_CLOCK_REF_init_zero;
 (void)in;
 p.counter_epoch=wire_pb_le(in+0,4);
 p.reference_id=wire_pb_le(in+4,2);
 p.reference_epoch=wire_pb_le(in+6,4);
 p.mapping_epoch=wire_pb_le(in+10,4);
 p.map_sequence=wire_pb_le(in+14,8);
 p.anchor_tick_us=wire_pb_le(in+22,8);
 p.anchor_tai_ns=wire_pb_signed(wire_pb_le(in+30,8),64);
 p.tick_hz=wire_pb_le(in+38,4);
 p.rate_correction_ppb=wire_pb_signed(wire_pb_le(in+42,8),64);
 if(wire_pb_le(in+50,1)>1)return 0;
 p.rate_bound_known=wire_pb_le(in+50,1);
 p.rate_error_ppb=wire_pb_le(in+51,4);
 p.valid_from_tick_us=wire_pb_le(in+55,8);
 p.valid_until_tick_us=wire_pb_le(in+63,8);
 if(wire_pb_le(in+71,1)>1)return 0;
 p.tai_valid=wire_pb_le(in+71,1);
 if(wire_pb_le(in+72,1)>1)return 0;
 p.utc_valid=wire_pb_le(in+72,1);
 p.tai_minus_utc_s=wire_pb_signed(wire_pb_le(in+73,4),32);
 p.leap_state=wire_pb_signed(wire_pb_le(in+77,2),16);
 if(wire_pb_le(in+79,1)>1)return 0;
 p.uncertainty_known=wire_pb_le(in+79,1);
 p.uncertainty_ns=wire_pb_le(in+80,8);
 p.qualification=(h743_v3_Wire_time_quality)wire_pb_le(in+88,1);
 p.state=(h743_v3_Wire_clock_state)wire_pb_le(in+89,1);
 p.reason_flags=wire_pb_le(in+90,4);
 p.pps_sequence=wire_pb_le(in+94,4);
 p.association_streak=wire_pb_le(in+98,1);
 p.source_epoch=wire_pb_le(in+99,4);
 p.timegps_sequence=wire_pb_le(in+103,8);
 p.timtp_sequence=wire_pb_le(in+111,8);
 p.raw_qerr_ps=wire_pb_signed(wire_pb_le(in+119,4),32);
 if(wire_pb_le(in+123,1)>1)return 0;
 p.qerr_valid=wire_pb_le(in+123,1);
 if(wire_pb_le(in+124,1)>1)return 0;
 p.integer_second_qualified=wire_pb_le(in+124,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_CLOCK_REF_fields,&p) || !wire_pb_admit(12,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_CLOCK_REF(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<125U || (!out && cap))return 0;
 h743_v3_CLOCK_REF p=h743_v3_CLOCK_REF_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_CLOCK_REF_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+4,(uint64_t)p.reference_id,2);
 wire_pb_put(out+6,(uint64_t)p.reference_epoch,4);
 wire_pb_put(out+10,(uint64_t)p.mapping_epoch,4);
 wire_pb_put(out+14,(uint64_t)p.map_sequence,8);
 wire_pb_put(out+22,(uint64_t)p.anchor_tick_us,8);
 wire_pb_put(out+30,(uint64_t)p.anchor_tai_ns,8);
 wire_pb_put(out+38,(uint64_t)p.tick_hz,4);
 wire_pb_put(out+42,(uint64_t)p.rate_correction_ppb,8);
 wire_pb_put(out+50,(uint64_t)p.rate_bound_known,1);
 wire_pb_put(out+51,(uint64_t)p.rate_error_ppb,4);
 wire_pb_put(out+55,(uint64_t)p.valid_from_tick_us,8);
 wire_pb_put(out+63,(uint64_t)p.valid_until_tick_us,8);
 wire_pb_put(out+71,(uint64_t)p.tai_valid,1);
 wire_pb_put(out+72,(uint64_t)p.utc_valid,1);
 wire_pb_put(out+73,(uint64_t)p.tai_minus_utc_s,4);
 wire_pb_put(out+77,(uint64_t)p.leap_state,2);
 wire_pb_put(out+79,(uint64_t)p.uncertainty_known,1);
 wire_pb_put(out+80,(uint64_t)p.uncertainty_ns,8);
 wire_pb_put(out+88,(uint64_t)p.qualification,1);
 wire_pb_put(out+89,(uint64_t)p.state,1);
 wire_pb_put(out+90,(uint64_t)p.reason_flags,4);
 wire_pb_put(out+94,(uint64_t)p.pps_sequence,4);
 wire_pb_put(out+98,(uint64_t)p.association_streak,1);
 wire_pb_put(out+99,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+103,(uint64_t)p.timegps_sequence,8);
 wire_pb_put(out+111,(uint64_t)p.timtp_sequence,8);
 wire_pb_put(out+119,(uint64_t)p.raw_qerr_ps,4);
 wire_pb_put(out+123,(uint64_t)p.qerr_valid,1);
 wire_pb_put(out+124,(uint64_t)p.integer_second_qualified,1);
 *written=125;return 1;
}
static int encode_TIMED_STATE(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=320U || (!in && n) || (!out && cap))return 0;
 h743_v3_TIMED_STATE p=h743_v3_TIMED_STATE_init_zero;
 (void)in;
 p.localization_sequence=wire_pb_le(in+0,4);
 p.heading_sequence=wire_pb_le(in+4,4);
 p.pose_sequence=wire_pb_le(in+8,8);
 p.evaluation_tick_us=wire_pb_le(in+16,8);
 p.counter_epoch=wire_pb_le(in+24,4);
 p.origin_epoch=wire_pb_le(in+28,4);
 if(wire_pb_le(in+32,1)>1)return 0;
 p.origin_valid=wire_pb_le(in+32,1);
 { uint64_t bits=(uint64_t)wire_pb_le(in+33,8);memcpy(&p.origin_lat,&bits,8); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+41,8);memcpy(&p.origin_lon,&bits,8); }
 if(wire_pb_le(in+49,1)>1)return 0;
 p.continuous=wire_pb_le(in+49,1);
 if(wire_pb_le(in+50,1)>1)return 0;
 p.heading_reliable=wire_pb_le(in+50,1);
 p.estimate_flags=wire_pb_le(in+51,1);
 p.map_sequence=wire_pb_le(in+52,8);
 p.reference_epoch=wire_pb_le(in+60,4);
 p.mapping_epoch=wire_pb_le(in+64,4);
 if(wire_pb_le(in+68,1)>1)return 0;
 p.tai_valid=wire_pb_le(in+68,1);
 p.tai_ns=wire_pb_signed(wire_pb_le(in+69,8),64);
 if(wire_pb_le(in+77,1)>1)return 0;
 p.utc_valid=wire_pb_le(in+77,1);
 if(wire_pb_le(in+78,1)>1)return 0;
 p.input_time_qualified=wire_pb_le(in+78,1);
 if(wire_pb_le(in+79,1)>1)return 0;
 p.input_uncertainty_known=wire_pb_le(in+79,1);
 p.input_uncertainty_ns=wire_pb_le(in+80,8);
 p.imu_raw.source_id=wire_pb_le(in+88,2);
 p.imu_raw.source_epoch=wire_pb_le(in+90,4);
 p.imu_raw.source_sequence=wire_pb_le(in+94,8);
 p.imu_raw.event=(h743_v3_Wire_time_event)wire_pb_le(in+102,1);
 p.imu_raw.event_tick_us=wire_pb_le(in+103,8);
 p.imu_raw.receive_tick_us=wire_pb_le(in+111,8);
 p.imu_raw.interval_start_tick_us=wire_pb_le(in+119,8);
 p.imu_raw.interval_end_tick_us=wire_pb_le(in+127,8);
 if(wire_pb_le(in+135,1)>1)return 0;
 p.imu_raw.event_time_valid=wire_pb_le(in+135,1);
 if(wire_pb_le(in+136,1)>1)return 0;
 p.imu_raw.physical_event_verified=wire_pb_le(in+136,1);
 if(wire_pb_le(in+137,1)>1)return 0;
 p.imu_raw.uncertainty_known=wire_pb_le(in+137,1);
 p.imu_raw.uncertainty_ns=wire_pb_le(in+138,8);
 p.imu_euler.source_id=wire_pb_le(in+146,2);
 p.imu_euler.source_epoch=wire_pb_le(in+148,4);
 p.imu_euler.source_sequence=wire_pb_le(in+152,8);
 p.imu_euler.event=(h743_v3_Wire_time_event)wire_pb_le(in+160,1);
 p.imu_euler.event_tick_us=wire_pb_le(in+161,8);
 p.imu_euler.receive_tick_us=wire_pb_le(in+169,8);
 p.imu_euler.interval_start_tick_us=wire_pb_le(in+177,8);
 p.imu_euler.interval_end_tick_us=wire_pb_le(in+185,8);
 if(wire_pb_le(in+193,1)>1)return 0;
 p.imu_euler.event_time_valid=wire_pb_le(in+193,1);
 if(wire_pb_le(in+194,1)>1)return 0;
 p.imu_euler.physical_event_verified=wire_pb_le(in+194,1);
 if(wire_pb_le(in+195,1)>1)return 0;
 p.imu_euler.uncertainty_known=wire_pb_le(in+195,1);
 p.imu_euler.uncertainty_ns=wire_pb_le(in+196,8);
 p.wheel.source_id=wire_pb_le(in+204,2);
 p.wheel.source_epoch=wire_pb_le(in+206,4);
 p.wheel.source_sequence=wire_pb_le(in+210,8);
 p.wheel.event=(h743_v3_Wire_time_event)wire_pb_le(in+218,1);
 p.wheel.event_tick_us=wire_pb_le(in+219,8);
 p.wheel.receive_tick_us=wire_pb_le(in+227,8);
 p.wheel.interval_start_tick_us=wire_pb_le(in+235,8);
 p.wheel.interval_end_tick_us=wire_pb_le(in+243,8);
 if(wire_pb_le(in+251,1)>1)return 0;
 p.wheel.event_time_valid=wire_pb_le(in+251,1);
 if(wire_pb_le(in+252,1)>1)return 0;
 p.wheel.physical_event_verified=wire_pb_le(in+252,1);
 if(wire_pb_le(in+253,1)>1)return 0;
 p.wheel.uncertainty_known=wire_pb_le(in+253,1);
 p.wheel.uncertainty_ns=wire_pb_le(in+254,8);
 p.gnss_aid.source_id=wire_pb_le(in+262,2);
 p.gnss_aid.source_epoch=wire_pb_le(in+264,4);
 p.gnss_aid.source_sequence=wire_pb_le(in+268,8);
 p.gnss_aid.event=(h743_v3_Wire_time_event)wire_pb_le(in+276,1);
 p.gnss_aid.event_tick_us=wire_pb_le(in+277,8);
 p.gnss_aid.receive_tick_us=wire_pb_le(in+285,8);
 p.gnss_aid.interval_start_tick_us=wire_pb_le(in+293,8);
 p.gnss_aid.interval_end_tick_us=wire_pb_le(in+301,8);
 if(wire_pb_le(in+309,1)>1)return 0;
 p.gnss_aid.event_time_valid=wire_pb_le(in+309,1);
 if(wire_pb_le(in+310,1)>1)return 0;
 p.gnss_aid.physical_event_verified=wire_pb_le(in+310,1);
 if(wire_pb_le(in+311,1)>1)return 0;
 p.gnss_aid.uncertainty_known=wire_pb_le(in+311,1);
 p.gnss_aid.uncertainty_ns=wire_pb_le(in+312,8);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_TIMED_STATE_fields,&p) || !wire_pb_admit(13,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_TIMED_STATE(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<320U || (!out && cap))return 0;
 h743_v3_TIMED_STATE p=h743_v3_TIMED_STATE_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_TIMED_STATE_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.localization_sequence,4);
 wire_pb_put(out+4,(uint64_t)p.heading_sequence,4);
 wire_pb_put(out+8,(uint64_t)p.pose_sequence,8);
 wire_pb_put(out+16,(uint64_t)p.evaluation_tick_us,8);
 wire_pb_put(out+24,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+28,(uint64_t)p.origin_epoch,4);
 wire_pb_put(out+32,(uint64_t)p.origin_valid,1);
 { uint64_t bits;memcpy(&bits,&p.origin_lat,8);wire_pb_put(out+33,bits,8); }
 { uint64_t bits;memcpy(&bits,&p.origin_lon,8);wire_pb_put(out+41,bits,8); }
 wire_pb_put(out+49,(uint64_t)p.continuous,1);
 wire_pb_put(out+50,(uint64_t)p.heading_reliable,1);
 wire_pb_put(out+51,(uint64_t)p.estimate_flags,1);
 wire_pb_put(out+52,(uint64_t)p.map_sequence,8);
 wire_pb_put(out+60,(uint64_t)p.reference_epoch,4);
 wire_pb_put(out+64,(uint64_t)p.mapping_epoch,4);
 wire_pb_put(out+68,(uint64_t)p.tai_valid,1);
 wire_pb_put(out+69,(uint64_t)p.tai_ns,8);
 wire_pb_put(out+77,(uint64_t)p.utc_valid,1);
 wire_pb_put(out+78,(uint64_t)p.input_time_qualified,1);
 wire_pb_put(out+79,(uint64_t)p.input_uncertainty_known,1);
 wire_pb_put(out+80,(uint64_t)p.input_uncertainty_ns,8);
 wire_pb_put(out+88,(uint64_t)p.imu_raw.source_id,2);
 wire_pb_put(out+90,(uint64_t)p.imu_raw.source_epoch,4);
 wire_pb_put(out+94,(uint64_t)p.imu_raw.source_sequence,8);
 wire_pb_put(out+102,(uint64_t)p.imu_raw.event,1);
 wire_pb_put(out+103,(uint64_t)p.imu_raw.event_tick_us,8);
 wire_pb_put(out+111,(uint64_t)p.imu_raw.receive_tick_us,8);
 wire_pb_put(out+119,(uint64_t)p.imu_raw.interval_start_tick_us,8);
 wire_pb_put(out+127,(uint64_t)p.imu_raw.interval_end_tick_us,8);
 wire_pb_put(out+135,(uint64_t)p.imu_raw.event_time_valid,1);
 wire_pb_put(out+136,(uint64_t)p.imu_raw.physical_event_verified,1);
 wire_pb_put(out+137,(uint64_t)p.imu_raw.uncertainty_known,1);
 wire_pb_put(out+138,(uint64_t)p.imu_raw.uncertainty_ns,8);
 wire_pb_put(out+146,(uint64_t)p.imu_euler.source_id,2);
 wire_pb_put(out+148,(uint64_t)p.imu_euler.source_epoch,4);
 wire_pb_put(out+152,(uint64_t)p.imu_euler.source_sequence,8);
 wire_pb_put(out+160,(uint64_t)p.imu_euler.event,1);
 wire_pb_put(out+161,(uint64_t)p.imu_euler.event_tick_us,8);
 wire_pb_put(out+169,(uint64_t)p.imu_euler.receive_tick_us,8);
 wire_pb_put(out+177,(uint64_t)p.imu_euler.interval_start_tick_us,8);
 wire_pb_put(out+185,(uint64_t)p.imu_euler.interval_end_tick_us,8);
 wire_pb_put(out+193,(uint64_t)p.imu_euler.event_time_valid,1);
 wire_pb_put(out+194,(uint64_t)p.imu_euler.physical_event_verified,1);
 wire_pb_put(out+195,(uint64_t)p.imu_euler.uncertainty_known,1);
 wire_pb_put(out+196,(uint64_t)p.imu_euler.uncertainty_ns,8);
 wire_pb_put(out+204,(uint64_t)p.wheel.source_id,2);
 wire_pb_put(out+206,(uint64_t)p.wheel.source_epoch,4);
 wire_pb_put(out+210,(uint64_t)p.wheel.source_sequence,8);
 wire_pb_put(out+218,(uint64_t)p.wheel.event,1);
 wire_pb_put(out+219,(uint64_t)p.wheel.event_tick_us,8);
 wire_pb_put(out+227,(uint64_t)p.wheel.receive_tick_us,8);
 wire_pb_put(out+235,(uint64_t)p.wheel.interval_start_tick_us,8);
 wire_pb_put(out+243,(uint64_t)p.wheel.interval_end_tick_us,8);
 wire_pb_put(out+251,(uint64_t)p.wheel.event_time_valid,1);
 wire_pb_put(out+252,(uint64_t)p.wheel.physical_event_verified,1);
 wire_pb_put(out+253,(uint64_t)p.wheel.uncertainty_known,1);
 wire_pb_put(out+254,(uint64_t)p.wheel.uncertainty_ns,8);
 wire_pb_put(out+262,(uint64_t)p.gnss_aid.source_id,2);
 wire_pb_put(out+264,(uint64_t)p.gnss_aid.source_epoch,4);
 wire_pb_put(out+268,(uint64_t)p.gnss_aid.source_sequence,8);
 wire_pb_put(out+276,(uint64_t)p.gnss_aid.event,1);
 wire_pb_put(out+277,(uint64_t)p.gnss_aid.event_tick_us,8);
 wire_pb_put(out+285,(uint64_t)p.gnss_aid.receive_tick_us,8);
 wire_pb_put(out+293,(uint64_t)p.gnss_aid.interval_start_tick_us,8);
 wire_pb_put(out+301,(uint64_t)p.gnss_aid.interval_end_tick_us,8);
 wire_pb_put(out+309,(uint64_t)p.gnss_aid.event_time_valid,1);
 wire_pb_put(out+310,(uint64_t)p.gnss_aid.physical_event_verified,1);
 wire_pb_put(out+311,(uint64_t)p.gnss_aid.uncertainty_known,1);
 wire_pb_put(out+312,(uint64_t)p.gnss_aid.uncertainty_ns,8);
 *written=320;return 1;
}
static int encode_GNSS_CONFIG_AUDIT(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=37U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_CONFIG_AUDIT p=h743_v3_GNSS_CONFIG_AUDIT_init_zero;
 (void)in;
 p.source_id=wire_pb_le(in+0,2);
 p.source_epoch=wire_pb_le(in+2,4);
 p.group=wire_pb_le(in+6,1);
 p.status=(h743_v3_Wire_gnss_audit_status)wire_pb_le(in+7,1);
 p.age_ms=wire_pb_le(in+8,4);
 p.valid_mask=wire_pb_le(in+12,1);
 p.value0=wire_pb_le(in+13,4);
 p.value1=wire_pb_le(in+17,4);
 p.value2=wire_pb_le(in+21,4);
 p.value3=wire_pb_le(in+25,4);
 p.value4=wire_pb_le(in+29,4);
 p.value5=wire_pb_le(in+33,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_CONFIG_AUDIT_fields,&p) || !wire_pb_admit(14,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_CONFIG_AUDIT(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<37U || (!out && cap))return 0;
 h743_v3_GNSS_CONFIG_AUDIT p=h743_v3_GNSS_CONFIG_AUDIT_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_CONFIG_AUDIT_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.source_id,2);
 wire_pb_put(out+2,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+6,(uint64_t)p.group,1);
 wire_pb_put(out+7,(uint64_t)p.status,1);
 wire_pb_put(out+8,(uint64_t)p.age_ms,4);
 wire_pb_put(out+12,(uint64_t)p.valid_mask,1);
 wire_pb_put(out+13,(uint64_t)p.value0,4);
 wire_pb_put(out+17,(uint64_t)p.value1,4);
 wire_pb_put(out+21,(uint64_t)p.value2,4);
 wire_pb_put(out+25,(uint64_t)p.value3,4);
 wire_pb_put(out+29,(uint64_t)p.value4,4);
 wire_pb_put(out+33,(uint64_t)p.value5,4);
 *written=37;return 1;
}
static int encode_HEADING_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=124U || (!in && n) || (!out && cap))return 0;
 h743_v3_HEADING_DIAG p=h743_v3_HEADING_DIAG_init_zero;
 (void)in;
 p.ts=wire_pb_le(in+0,4);
 p.raw_ts=wire_pb_le(in+4,4);
 p.euler_ts=wire_pb_le(in+8,4);
 p.counter_epoch=wire_pb_le(in+12,4);
 p.pose_sequence=wire_pb_le(in+16,8);
 p.evaluation_age_us=wire_pb_le(in+24,4);
 p.imu_source_epoch=wire_pb_le(in+28,4);
 p.raw_sequence=wire_pb_le(in+32,8);
 p.euler_sequence=wire_pb_le(in+40,8);
 p.raw_receive_age_us=wire_pb_le(in+48,4);
 p.euler_receive_age_us=wire_pb_le(in+52,4);
 p.flags=wire_pb_le(in+56,2);
 { uint32_t bits=(uint32_t)wire_pb_le(in+58,4);memcpy(&p.gyro_x_rps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+62,4);memcpy(&p.gyro_y_rps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+66,4);memcpy(&p.gyro_z_rps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+70,4);memcpy(&p.roll_rad,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+74,4);memcpy(&p.pitch_rad,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+78,4);memcpy(&p.raw_yaw_rate_dps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+82,4);memcpy(&p.applied_yaw_rate_dps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+86,4);memcpy(&p.turn_step_deg,&bits,4); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+90,8);memcpy(&p.raw_turn_deg,&bits,8); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+98,8);memcpy(&p.applied_turn_deg,&bits,8); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+106,4);memcpy(&p.cal_scale,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+110,4);memcpy(&p.cal_bias_dps,&bits,4); }
 p.cal_updates=wire_pb_le(in+114,4);
 p.cal_rejected=wire_pb_le(in+118,4);
 p.cal_window_count=wire_pb_le(in+122,1);
 p.cal_stable_intervals=wire_pb_le(in+123,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_HEADING_DIAG_fields,&p) || !wire_pb_admit(15,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_HEADING_DIAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<124U || (!out && cap))return 0;
 h743_v3_HEADING_DIAG p=h743_v3_HEADING_DIAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_HEADING_DIAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.ts,4);
 wire_pb_put(out+4,(uint64_t)p.raw_ts,4);
 wire_pb_put(out+8,(uint64_t)p.euler_ts,4);
 wire_pb_put(out+12,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+16,(uint64_t)p.pose_sequence,8);
 wire_pb_put(out+24,(uint64_t)p.evaluation_age_us,4);
 wire_pb_put(out+28,(uint64_t)p.imu_source_epoch,4);
 wire_pb_put(out+32,(uint64_t)p.raw_sequence,8);
 wire_pb_put(out+40,(uint64_t)p.euler_sequence,8);
 wire_pb_put(out+48,(uint64_t)p.raw_receive_age_us,4);
 wire_pb_put(out+52,(uint64_t)p.euler_receive_age_us,4);
 wire_pb_put(out+56,(uint64_t)p.flags,2);
 { uint32_t bits;memcpy(&bits,&p.gyro_x_rps,4);wire_pb_put(out+58,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.gyro_y_rps,4);wire_pb_put(out+62,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.gyro_z_rps,4);wire_pb_put(out+66,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.roll_rad,4);wire_pb_put(out+70,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.pitch_rad,4);wire_pb_put(out+74,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.raw_yaw_rate_dps,4);wire_pb_put(out+78,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.applied_yaw_rate_dps,4);wire_pb_put(out+82,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.turn_step_deg,4);wire_pb_put(out+86,bits,4); }
 { uint64_t bits;memcpy(&bits,&p.raw_turn_deg,8);wire_pb_put(out+90,bits,8); }
 { uint64_t bits;memcpy(&bits,&p.applied_turn_deg,8);wire_pb_put(out+98,bits,8); }
 { uint32_t bits;memcpy(&bits,&p.cal_scale,4);wire_pb_put(out+106,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.cal_bias_dps,4);wire_pb_put(out+110,bits,4); }
 wire_pb_put(out+114,(uint64_t)p.cal_updates,4);
 wire_pb_put(out+118,(uint64_t)p.cal_rejected,4);
 wire_pb_put(out+122,(uint64_t)p.cal_window_count,1);
 wire_pb_put(out+123,(uint64_t)p.cal_stable_intervals,1);
 *written=124;return 1;
}
static int encode_PROBE_REQ(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=0U || (!in && n) || (!out && cap))return 0;
 h743_v3_PROBE_REQ p=h743_v3_PROBE_REQ_init_zero;
 (void)in;
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_PROBE_REQ_fields,&p) || !wire_pb_admit(240,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_PROBE_REQ(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 (void)cap;
 h743_v3_PROBE_REQ p=h743_v3_PROBE_REQ_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_PROBE_REQ_fields,&p))return 0;
 (void)out;
 *written=0;return 1;
}
static int encode_PROBE_REPLY(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=28U || (!in && n) || (!out && cap))return 0;
 h743_v3_PROBE_REPLY p=h743_v3_PROBE_REPLY_init_zero;
 (void)in;
 memcpy(p.echo_nonce,in+0,16);
 p.m2_tick_us=wire_pb_le(in+16,8);
 p.m3_delta_us=wire_pb_le(in+24,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_PROBE_REPLY_fields,&p) || !wire_pb_admit(241,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_PROBE_REPLY(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<28U || (!out && cap))return 0;
 h743_v3_PROBE_REPLY p=h743_v3_PROBE_REPLY_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_PROBE_REPLY_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.echo_nonce,16);
 wire_pb_put(out+16,(uint64_t)p.m2_tick_us,8);
 wire_pb_put(out+24,(uint64_t)p.m3_delta_us,4);
 *written=28;return 1;
}
static int encode_COARSE_UTC_SEED(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=28U || (!in && n) || (!out && cap))return 0;
 h743_v3_COARSE_UTC_SEED p=h743_v3_COARSE_UTC_SEED_init_zero;
 (void)in;
 memcpy(p.echo_host_nonce,in+0,16);
 p.utc_lower_ns=wire_pb_signed(wire_pb_le(in+16,8),64);
 p.interval_width_ns=wire_pb_le(in+24,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_COARSE_UTC_SEED_fields,&p) || !wire_pb_admit(242,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_COARSE_UTC_SEED(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<28U || (!out && cap))return 0;
 h743_v3_COARSE_UTC_SEED p=h743_v3_COARSE_UTC_SEED_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_COARSE_UTC_SEED_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.echo_host_nonce,16);
 wire_pb_put(out+16,(uint64_t)p.utc_lower_ns,8);
 wire_pb_put(out+24,(uint64_t)p.interval_width_ns,4);
 *written=28;return 1;
}
static int encode_GNSS_RELAY_OPEN(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=25U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_OPEN p=h743_v3_GNSS_RELAY_OPEN_init_zero;
 (void)in;
 memcpy(p.relay_nonce,in+0,16);
 memcpy(p.expected_uid,in+16,5);
 p.target_epoch=wire_pb_le(in+21,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_RELAY_OPEN_fields,&p) || !wire_pb_admit(243,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_RELAY_OPEN(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<25U || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_OPEN p=h743_v3_GNSS_RELAY_OPEN_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_RELAY_OPEN_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.relay_nonce,16);
 memcpy(out+16,p.expected_uid,5);
 wire_pb_put(out+21,(uint64_t)p.target_epoch,4);
 *written=25;return 1;
}
static int encode_GNSS_RTCM_FRAGMENT(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=92U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_RTCM_FRAGMENT p=h743_v3_GNSS_RTCM_FRAGMENT_init_zero;
 (void)in;
 memcpy(p.relay_nonce,in+0,16);
 p.target_epoch=wire_pb_le(in+16,4);
 p.offset=wire_pb_le(in+20,2);
 p.total_length=wire_pb_le(in+22,2);
 p.remaining_ttl_ms=wire_pb_le(in+24,2);
 size_t length_26=(size_t)wire_pb_le(in+26,2);
 if(length_26>64)return 0;
 for(size_t i=length_26;i<64;++i)if(in[28+i])return 0;
 p.data.size=(pb_size_t)length_26;memcpy(p.data.bytes,in+28,length_26);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_RTCM_FRAGMENT_fields,&p) || !wire_pb_admit(244,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_RTCM_FRAGMENT(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<92U || (!out && cap))return 0;
 h743_v3_GNSS_RTCM_FRAGMENT p=h743_v3_GNSS_RTCM_FRAGMENT_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_RTCM_FRAGMENT_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.relay_nonce,16);
 wire_pb_put(out+16,(uint64_t)p.target_epoch,4);
 wire_pb_put(out+20,(uint64_t)p.offset,2);
 wire_pb_put(out+22,(uint64_t)p.total_length,2);
 wire_pb_put(out+24,(uint64_t)p.remaining_ttl_ms,2);
 wire_pb_put(out+26,p.data.size,2);memset(out+28,0,64);memcpy(out+28,p.data.bytes,p.data.size);
 *written=92;return 1;
}
static int encode_GNSS_RELAY_ACK(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=25U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_ACK p=h743_v3_GNSS_RELAY_ACK_init_zero;
 (void)in;
 memcpy(p.relay_nonce,in+0,16);
 p.target_epoch=wire_pb_le(in+16,4);
 p.next_offset=wire_pb_le(in+20,2);
 p.credit_bytes=wire_pb_le(in+22,1);
 p.state=(h743_v3_Wire_relay_state)wire_pb_le(in+23,1);
 p.reason=(h743_v3_Wire_relay_reason)wire_pb_le(in+24,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_RELAY_ACK_fields,&p) || !wire_pb_admit(245,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_RELAY_ACK(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<25U || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_ACK p=h743_v3_GNSS_RELAY_ACK_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_RELAY_ACK_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.relay_nonce,16);
 wire_pb_put(out+16,(uint64_t)p.target_epoch,4);
 wire_pb_put(out+20,(uint64_t)p.next_offset,2);
 wire_pb_put(out+22,(uint64_t)p.credit_bytes,1);
 wire_pb_put(out+23,(uint64_t)p.state,1);
 wire_pb_put(out+24,(uint64_t)p.reason,1);
 *written=25;return 1;
}
static int encode_GNSS_GGA(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=180U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_GGA p=h743_v3_GNSS_GGA_init_zero;
 (void)in;
 memcpy(p.relay_nonce,in+0,16);
 p.target_epoch=wire_pb_le(in+16,4);
 p.target_source_id=wire_pb_le(in+20,2);
 memcpy(p.target_uid,in+22,5);
 p.source_epoch=wire_pb_le(in+27,4);
 p.configuration_sequence=wire_pb_le(in+31,4);
 p.pvt_itow_ms=wire_pb_le(in+35,4);
 p.pvt_received_tick_us=wire_pb_le(in+39,8);
 p.pvt_receive_age_ms=wire_pb_le(in+47,2);
 if(wire_pb_le(in+49,1)>1)return 0;
 p.pvt_valid=wire_pb_le(in+49,1);
 size_t length_50=(size_t)wire_pb_le(in+50,2);
 if(length_50>128)return 0;
 for(size_t i=length_50;i<128;++i)if(in[52+i])return 0;
 p.gga.size=(pb_size_t)length_50;memcpy(p.gga.bytes,in+52,length_50);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_GGA_fields,&p) || !wire_pb_admit(246,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_GGA(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<180U || (!out && cap))return 0;
 h743_v3_GNSS_GGA p=h743_v3_GNSS_GGA_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_GGA_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.relay_nonce,16);
 wire_pb_put(out+16,(uint64_t)p.target_epoch,4);
 wire_pb_put(out+20,(uint64_t)p.target_source_id,2);
 memcpy(out+22,p.target_uid,5);
 wire_pb_put(out+27,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+31,(uint64_t)p.configuration_sequence,4);
 wire_pb_put(out+35,(uint64_t)p.pvt_itow_ms,4);
 wire_pb_put(out+39,(uint64_t)p.pvt_received_tick_us,8);
 wire_pb_put(out+47,(uint64_t)p.pvt_receive_age_ms,2);
 wire_pb_put(out+49,(uint64_t)p.pvt_valid,1);
 wire_pb_put(out+50,p.gga.size,2);memset(out+52,0,128);memcpy(out+52,p.gga.bytes,p.gga.size);
 *written=180;return 1;
}
static int encode_GNSS_RELAY_STATUS(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=40U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_STATUS p=h743_v3_GNSS_RELAY_STATUS_init_zero;
 (void)in;
 p.source_id=wire_pb_le(in+0,2);
 p.source_epoch=wire_pb_le(in+2,4);
 p.target_epoch=wire_pb_le(in+6,4);
 memcpy(p.receiver_uid,in+10,5);
 p.receiver_uart=wire_pb_le(in+15,1);
 p.uart_baud=wire_pb_le(in+16,4);
 p.proof_flags=wire_pb_le(in+20,1);
 p.moving_rate=wire_pb_le(in+21,1);
 p.configuration_sequence=wire_pb_le(in+22,4);
 p.proof_age_ms=wire_pb_le(in+26,4);
 p.role=(h743_v3_Wire_gnss_role)wire_pb_le(in+30,1);
 p.reason=(h743_v3_Wire_relay_reason)wire_pb_le(in+31,1);
 p.tx_completed_frames=wire_pb_le(in+32,4);
 p.tx_failed_frames=wire_pb_le(in+36,4);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_RELAY_STATUS_fields,&p) || !wire_pb_admit(247,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_RELAY_STATUS(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<40U || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_STATUS p=h743_v3_GNSS_RELAY_STATUS_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_RELAY_STATUS_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.source_id,2);
 wire_pb_put(out+2,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+6,(uint64_t)p.target_epoch,4);
 memcpy(out+10,p.receiver_uid,5);
 wire_pb_put(out+15,(uint64_t)p.receiver_uart,1);
 wire_pb_put(out+16,(uint64_t)p.uart_baud,4);
 wire_pb_put(out+20,(uint64_t)p.proof_flags,1);
 wire_pb_put(out+21,(uint64_t)p.moving_rate,1);
 wire_pb_put(out+22,(uint64_t)p.configuration_sequence,4);
 wire_pb_put(out+26,(uint64_t)p.proof_age_ms,4);
 wire_pb_put(out+30,(uint64_t)p.role,1);
 wire_pb_put(out+31,(uint64_t)p.reason,1);
 wire_pb_put(out+32,(uint64_t)p.tx_completed_frames,4);
 wire_pb_put(out+36,(uint64_t)p.tx_failed_frames,4);
 *written=40;return 1;
}
static int encode_GNSS_RELAY_CLOSE(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=16U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_CLOSE p=h743_v3_GNSS_RELAY_CLOSE_init_zero;
 (void)in;
 memcpy(p.relay_nonce,in+0,16);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_RELAY_CLOSE_fields,&p) || !wire_pb_admit(248,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_RELAY_CLOSE(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<16U || (!out && cap))return 0;
 h743_v3_GNSS_RELAY_CLOSE p=h743_v3_GNSS_RELAY_CLOSE_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_RELAY_CLOSE_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.relay_nonce,16);
 *written=16;return 1;
}
static int encode_GNSS_PVT(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=90U || (!in && n) || (!out && cap))return 0;
 h743_v3_GNSS_PVT p=h743_v3_GNSS_PVT_init_zero;
 (void)in;
 p.source_id=wire_pb_le(in+0,2);
 p.counter_epoch=wire_pb_le(in+2,4);
 p.source_epoch=wire_pb_le(in+6,4);
 p.source_sequence=wire_pb_le(in+10,8);
 p.itow_ms=wire_pb_le(in+18,4);
 p.received_tick_us=wire_pb_le(in+22,8);
 p.receive_age_ms=wire_pb_le(in+30,4);
 { uint64_t bits=(uint64_t)wire_pb_le(in+34,8);memcpy(&p.latitude_deg,&bits,8); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+42,8);memcpy(&p.longitude_deg,&bits,8); }
 { uint64_t bits=(uint64_t)wire_pb_le(in+50,8);memcpy(&p.ellipsoid_height_m,&bits,8); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+58,4);memcpy(&p.velocity_east_mps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+62,4);memcpy(&p.velocity_north_mps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+66,4);memcpy(&p.velocity_up_mps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+70,4);memcpy(&p.horizontal_accuracy_m,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+74,4);memcpy(&p.vertical_accuracy_m,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+78,4);memcpy(&p.speed_accuracy_mps,&bits,4); }
 p.fix_type=wire_pb_le(in+82,1);
 p.rtk_status=wire_pb_le(in+83,1);
 p.num_sv=wire_pb_le(in+84,1);
 if(wire_pb_le(in+85,1)>1)return 0;
 p.fix_ok=wire_pb_le(in+85,1);
 if(wire_pb_le(in+86,1)>1)return 0;
 p.differential=wire_pb_le(in+86,1);
 if(wire_pb_le(in+87,1)>1)return 0;
 p.position_valid=wire_pb_le(in+87,1);
 if(wire_pb_le(in+88,1)>1)return 0;
 p.velocity_valid=wire_pb_le(in+88,1);
 if(wire_pb_le(in+89,1)>1)return 0;
 p.receive_time_valid=wire_pb_le(in+89,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_GNSS_PVT_fields,&p) || !wire_pb_admit(16,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_GNSS_PVT(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<90U || (!out && cap))return 0;
 h743_v3_GNSS_PVT p=h743_v3_GNSS_PVT_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_GNSS_PVT_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.source_id,2);
 wire_pb_put(out+2,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+6,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+10,(uint64_t)p.source_sequence,8);
 wire_pb_put(out+18,(uint64_t)p.itow_ms,4);
 wire_pb_put(out+22,(uint64_t)p.received_tick_us,8);
 wire_pb_put(out+30,(uint64_t)p.receive_age_ms,4);
 { uint64_t bits;memcpy(&bits,&p.latitude_deg,8);wire_pb_put(out+34,bits,8); }
 { uint64_t bits;memcpy(&bits,&p.longitude_deg,8);wire_pb_put(out+42,bits,8); }
 { uint64_t bits;memcpy(&bits,&p.ellipsoid_height_m,8);wire_pb_put(out+50,bits,8); }
 { uint32_t bits;memcpy(&bits,&p.velocity_east_mps,4);wire_pb_put(out+58,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.velocity_north_mps,4);wire_pb_put(out+62,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.velocity_up_mps,4);wire_pb_put(out+66,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.horizontal_accuracy_m,4);wire_pb_put(out+70,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.vertical_accuracy_m,4);wire_pb_put(out+74,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.speed_accuracy_mps,4);wire_pb_put(out+78,bits,4); }
 wire_pb_put(out+82,(uint64_t)p.fix_type,1);
 wire_pb_put(out+83,(uint64_t)p.rtk_status,1);
 wire_pb_put(out+84,(uint64_t)p.num_sv,1);
 wire_pb_put(out+85,(uint64_t)p.fix_ok,1);
 wire_pb_put(out+86,(uint64_t)p.differential,1);
 wire_pb_put(out+87,(uint64_t)p.position_valid,1);
 wire_pb_put(out+88,(uint64_t)p.velocity_valid,1);
 wire_pb_put(out+89,(uint64_t)p.receive_time_valid,1);
 *written=90;return 1;
}
static int encode_RAW_IMU(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=56U || (!in && n) || (!out && cap))return 0;
 h743_v3_RAW_IMU p=h743_v3_RAW_IMU_init_zero;
 (void)in;
 p.source_id=wire_pb_le(in+0,2);
 p.counter_epoch=wire_pb_le(in+2,4);
 p.source_epoch=wire_pb_le(in+6,4);
 p.source_sequence=wire_pb_le(in+10,8);
 p.received_tick_us=wire_pb_le(in+18,8);
 p.receive_age_ms=wire_pb_le(in+26,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+30,4);memcpy(&p.accel_x_mps2,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+34,4);memcpy(&p.accel_y_mps2,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+38,4);memcpy(&p.accel_z_mps2,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+42,4);memcpy(&p.gyro_x_rps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+46,4);memcpy(&p.gyro_y_rps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+50,4);memcpy(&p.gyro_z_rps,&bits,4); }
 if(wire_pb_le(in+54,1)>1)return 0;
 p.raw_valid=wire_pb_le(in+54,1);
 if(wire_pb_le(in+55,1)>1)return 0;
 p.receive_time_valid=wire_pb_le(in+55,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_RAW_IMU_fields,&p) || !wire_pb_admit(17,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_RAW_IMU(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<56U || (!out && cap))return 0;
 h743_v3_RAW_IMU p=h743_v3_RAW_IMU_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_RAW_IMU_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.source_id,2);
 wire_pb_put(out+2,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+6,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+10,(uint64_t)p.source_sequence,8);
 wire_pb_put(out+18,(uint64_t)p.received_tick_us,8);
 wire_pb_put(out+26,(uint64_t)p.receive_age_ms,4);
 { uint32_t bits;memcpy(&bits,&p.accel_x_mps2,4);wire_pb_put(out+30,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.accel_y_mps2,4);wire_pb_put(out+34,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.accel_z_mps2,4);wire_pb_put(out+38,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.gyro_x_rps,4);wire_pb_put(out+42,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.gyro_y_rps,4);wire_pb_put(out+46,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.gyro_z_rps,4);wire_pb_put(out+50,bits,4); }
 wire_pb_put(out+54,(uint64_t)p.raw_valid,1);
 wire_pb_put(out+55,(uint64_t)p.receive_time_valid,1);
 *written=56;return 1;
}
static int encode_RAW_WHEEL(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=75U || (!in && n) || (!out && cap))return 0;
 h743_v3_RAW_WHEEL p=h743_v3_RAW_WHEEL_init_zero;
 (void)in;
 p.source_id=wire_pb_le(in+0,2);
 p.counter_epoch=wire_pb_le(in+2,4);
 p.source_epoch=wire_pb_le(in+6,4);
 p.source_sequence=wire_pb_le(in+10,8);
 p.received_tick_us=wire_pb_le(in+18,8);
 p.receive_age_ms=wire_pb_le(in+26,4);
 p.interval_start_tick_us=wire_pb_le(in+30,8);
 p.interval_end_tick_us=wire_pb_le(in+38,8);
 { uint32_t bits=(uint32_t)wire_pb_le(in+46,4);memcpy(&p.left_mps,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+50,4);memcpy(&p.right_mps,&bits,4); }
 p.left_pulse_count=wire_pb_le(in+54,4);
 p.right_pulse_count=wire_pb_le(in+58,4);
 p.left_age_ms=wire_pb_le(in+62,4);
 p.right_age_ms=wire_pb_le(in+66,4);
 if(wire_pb_le(in+70,1)>1)return 0;
 p.left_valid=wire_pb_le(in+70,1);
 if(wire_pb_le(in+71,1)>1)return 0;
 p.right_valid=wire_pb_le(in+71,1);
 if(wire_pb_le(in+72,1)>1)return 0;
 p.direction_mismatch=wire_pb_le(in+72,1);
 if(wire_pb_le(in+73,1)>1)return 0;
 p.event_time_valid=wire_pb_le(in+73,1);
 if(wire_pb_le(in+74,1)>1)return 0;
 p.receive_time_valid=wire_pb_le(in+74,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_RAW_WHEEL_fields,&p) || !wire_pb_admit(18,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_RAW_WHEEL(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<75U || (!out && cap))return 0;
 h743_v3_RAW_WHEEL p=h743_v3_RAW_WHEEL_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_RAW_WHEEL_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.source_id,2);
 wire_pb_put(out+2,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+6,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+10,(uint64_t)p.source_sequence,8);
 wire_pb_put(out+18,(uint64_t)p.received_tick_us,8);
 wire_pb_put(out+26,(uint64_t)p.receive_age_ms,4);
 wire_pb_put(out+30,(uint64_t)p.interval_start_tick_us,8);
 wire_pb_put(out+38,(uint64_t)p.interval_end_tick_us,8);
 { uint32_t bits;memcpy(&bits,&p.left_mps,4);wire_pb_put(out+46,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.right_mps,4);wire_pb_put(out+50,bits,4); }
 wire_pb_put(out+54,(uint64_t)p.left_pulse_count,4);
 wire_pb_put(out+58,(uint64_t)p.right_pulse_count,4);
 wire_pb_put(out+62,(uint64_t)p.left_age_ms,4);
 wire_pb_put(out+66,(uint64_t)p.right_age_ms,4);
 wire_pb_put(out+70,(uint64_t)p.left_valid,1);
 wire_pb_put(out+71,(uint64_t)p.right_valid,1);
 wire_pb_put(out+72,(uint64_t)p.direction_mismatch,1);
 wire_pb_put(out+73,(uint64_t)p.event_time_valid,1);
 wire_pb_put(out+74,(uint64_t)p.receive_time_valid,1);
 *written=75;return 1;
}
static int encode_RAW_MAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=44U || (!in && n) || (!out && cap))return 0;
 h743_v3_RAW_MAG p=h743_v3_RAW_MAG_init_zero;
 (void)in;
 p.source_id=wire_pb_le(in+0,2);
 p.counter_epoch=wire_pb_le(in+2,4);
 p.source_epoch=wire_pb_le(in+6,4);
 p.source_sequence=wire_pb_le(in+10,8);
 p.received_tick_us=wire_pb_le(in+18,8);
 p.receive_age_ms=wire_pb_le(in+26,4);
 { uint32_t bits=(uint32_t)wire_pb_le(in+30,4);memcpy(&p.mag_x_ut,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+34,4);memcpy(&p.mag_y_ut,&bits,4); }
 { uint32_t bits=(uint32_t)wire_pb_le(in+38,4);memcpy(&p.mag_z_ut,&bits,4); }
 if(wire_pb_le(in+42,1)>1)return 0;
 p.raw_valid=wire_pb_le(in+42,1);
 if(wire_pb_le(in+43,1)>1)return 0;
 p.receive_time_valid=wire_pb_le(in+43,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_RAW_MAG_fields,&p) || !wire_pb_admit(19,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_RAW_MAG(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<44U || (!out && cap))return 0;
 h743_v3_RAW_MAG p=h743_v3_RAW_MAG_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_RAW_MAG_fields,&p))return 0;
 (void)out;
 wire_pb_put(out+0,(uint64_t)p.source_id,2);
 wire_pb_put(out+2,(uint64_t)p.counter_epoch,4);
 wire_pb_put(out+6,(uint64_t)p.source_epoch,4);
 wire_pb_put(out+10,(uint64_t)p.source_sequence,8);
 wire_pb_put(out+18,(uint64_t)p.received_tick_us,8);
 wire_pb_put(out+26,(uint64_t)p.receive_age_ms,4);
 { uint32_t bits;memcpy(&bits,&p.mag_x_ut,4);wire_pb_put(out+30,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.mag_y_ut,4);wire_pb_put(out+34,bits,4); }
 { uint32_t bits;memcpy(&bits,&p.mag_z_ut,4);wire_pb_put(out+38,bits,4); }
 wire_pb_put(out+42,(uint64_t)p.raw_valid,1);
 wire_pb_put(out+43,(uint64_t)p.receive_time_valid,1);
 *written=44;return 1;
}
static int encode_BOOT_ENTER_REQ(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=16U || (!in && n) || (!out && cap))return 0;
 h743_v3_BOOT_ENTER_REQ p=h743_v3_BOOT_ENTER_REQ_init_zero;
 (void)in;
 memcpy(p.request_nonce,in+0,16);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_BOOT_ENTER_REQ_fields,&p) || !wire_pb_admit(249,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_BOOT_ENTER_REQ(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<16U || (!out && cap))return 0;
 h743_v3_BOOT_ENTER_REQ p=h743_v3_BOOT_ENTER_REQ_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_BOOT_ENTER_REQ_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.request_nonce,16);
 *written=16;return 1;
}
static int encode_BOOT_ENTER_ACK(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(n!=17U || (!in && n) || (!out && cap))return 0;
 h743_v3_BOOT_ENTER_ACK p=h743_v3_BOOT_ENTER_ACK_init_zero;
 (void)in;
 memcpy(p.request_nonce,in+0,16);
 p.status=wire_pb_le(in+16,1);
 pb_ostream_t stream=pb_ostream_from_buffer(out,cap);
 if(!pb_encode(&stream,h743_v3_BOOT_ENTER_ACK_fields,&p) || !wire_pb_admit(250,out,stream.bytes_written))return 0;
 *written=stream.bytes_written;return 1;
}
static int decode_BOOT_ENTER_ACK(const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(cap<17U || (!out && cap))return 0;
 h743_v3_BOOT_ENTER_ACK p=h743_v3_BOOT_ENTER_ACK_init_zero;
 pb_istream_t stream=pb_istream_from_buffer(in,n);
 if(!pb_decode(&stream,h743_v3_BOOT_ENTER_ACK_fields,&p))return 0;
 (void)out;
 memcpy(out+0,p.request_nonce,16);
 wire_pb_put(out+16,(uint64_t)p.status,1);
 *written=17;return 1;
}
int wire_pb_encode(uint8_t kind,const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(!written)return 0;
 if(cap>742)cap=742;
 *written=0;switch(kind) {
 case 1:return encode_HELLO(in,n,out,cap,written);
 case 2:return encode_LOCALIZATION(in,n,out,cap,written);
 case 3:return encode_HEADING_FUSION(in,n,out,cap,written);
 case 4:return encode_WHEEL(in,n,out,cap,written);
 case 5:return encode_NAV_DIAG(in,n,out,cap,written);
 case 6:return encode_RUNTIME_DIAG(in,n,out,cap,written);
 case 7:return encode_F9P_DIAG(in,n,out,cap,written);
 case 8:return encode_RTK_DIAG(in,n,out,cap,written);
 case 9:return encode_DUAL_GNSS(in,n,out,cap,written);
 case 10:return encode_TIME_DIAG(in,n,out,cap,written);
 case 12:return encode_CLOCK_REF(in,n,out,cap,written);
 case 13:return encode_TIMED_STATE(in,n,out,cap,written);
 case 14:return encode_GNSS_CONFIG_AUDIT(in,n,out,cap,written);
 case 15:return encode_HEADING_DIAG(in,n,out,cap,written);
 case 240:return encode_PROBE_REQ(in,n,out,cap,written);
 case 241:return encode_PROBE_REPLY(in,n,out,cap,written);
 case 242:return encode_COARSE_UTC_SEED(in,n,out,cap,written);
 case 243:return encode_GNSS_RELAY_OPEN(in,n,out,cap,written);
 case 244:return encode_GNSS_RTCM_FRAGMENT(in,n,out,cap,written);
 case 245:return encode_GNSS_RELAY_ACK(in,n,out,cap,written);
 case 246:return encode_GNSS_GGA(in,n,out,cap,written);
 case 247:return encode_GNSS_RELAY_STATUS(in,n,out,cap,written);
 case 248:return encode_GNSS_RELAY_CLOSE(in,n,out,cap,written);
 case 16:return encode_GNSS_PVT(in,n,out,cap,written);
 case 17:return encode_RAW_IMU(in,n,out,cap,written);
 case 18:return encode_RAW_WHEEL(in,n,out,cap,written);
 case 19:return encode_RAW_MAG(in,n,out,cap,written);
 case 249:return encode_BOOT_ENTER_REQ(in,n,out,cap,written);
 case 250:return encode_BOOT_ENTER_ACK(in,n,out,cap,written);
 default:return 0;
 }}
int wire_pb_decode(uint8_t kind,const uint8_t *in,size_t n,uint8_t *out,size_t cap,size_t *written) {
 if(!written)return 0;
 *written=0;
 if(!wire_pb_admit(kind,in,n))return 0;
 switch(kind) {
 case 1:return decode_HELLO(in,n,out,cap,written);
 case 2:return decode_LOCALIZATION(in,n,out,cap,written);
 case 3:return decode_HEADING_FUSION(in,n,out,cap,written);
 case 4:return decode_WHEEL(in,n,out,cap,written);
 case 5:return decode_NAV_DIAG(in,n,out,cap,written);
 case 6:return decode_RUNTIME_DIAG(in,n,out,cap,written);
 case 7:return decode_F9P_DIAG(in,n,out,cap,written);
 case 8:return decode_RTK_DIAG(in,n,out,cap,written);
 case 9:return decode_DUAL_GNSS(in,n,out,cap,written);
 case 10:return decode_TIME_DIAG(in,n,out,cap,written);
 case 12:return decode_CLOCK_REF(in,n,out,cap,written);
 case 13:return decode_TIMED_STATE(in,n,out,cap,written);
 case 14:return decode_GNSS_CONFIG_AUDIT(in,n,out,cap,written);
 case 15:return decode_HEADING_DIAG(in,n,out,cap,written);
 case 240:return decode_PROBE_REQ(in,n,out,cap,written);
 case 241:return decode_PROBE_REPLY(in,n,out,cap,written);
 case 242:return decode_COARSE_UTC_SEED(in,n,out,cap,written);
 case 243:return decode_GNSS_RELAY_OPEN(in,n,out,cap,written);
 case 244:return decode_GNSS_RTCM_FRAGMENT(in,n,out,cap,written);
 case 245:return decode_GNSS_RELAY_ACK(in,n,out,cap,written);
 case 246:return decode_GNSS_GGA(in,n,out,cap,written);
 case 247:return decode_GNSS_RELAY_STATUS(in,n,out,cap,written);
 case 248:return decode_GNSS_RELAY_CLOSE(in,n,out,cap,written);
 case 16:return decode_GNSS_PVT(in,n,out,cap,written);
 case 17:return decode_RAW_IMU(in,n,out,cap,written);
 case 18:return decode_RAW_WHEEL(in,n,out,cap,written);
 case 19:return decode_RAW_MAG(in,n,out,cap,written);
 case 249:return decode_BOOT_ENTER_REQ(in,n,out,cap,written);
 case 250:return decode_BOOT_ENTER_ACK(in,n,out,cap,written);
 default:return 0;
 }}
