#include "fusion_timing.h"
#include <string.h>
#include <math.h>
void fusion_history_init(fusion_history_t *h){memset(h,0,sizeof(*h));}
static const fusion_history_record_t *at(const fusion_history_t *h,unsigned logical)
{return &h->records[(h->head+FUSION_HISTORY_CAPACITY-h->count+logical)%FUSION_HISTORY_CAPACITY];}
void fusion_history_push(fusion_history_t *h,uint64_t tick,double e,double n,double gyro,uint32_t epoch,uint8_t continuous)
{
  if(!continuous || h->epoch!=epoch || (h->count && tick<at(h,h->count-1U)->tick_us))h->count=0;
  h->epoch=epoch;
  if(!isfinite(e)||!isfinite(n)||!isfinite(gyro))return;
  if(h->count && tick==at(h,h->count-1U)->tick_us) {
    h->records[(h->head+FUSION_HISTORY_CAPACITY-1U)%FUSION_HISTORY_CAPACITY]=(fusion_history_record_t){tick,e,n,gyro};return;
  }
  h->records[h->head]=(fusion_history_record_t){tick,e,n,gyro};
  h->head=(h->head+1U)%FUSION_HISTORY_CAPACITY;
  if(h->count<FUSION_HISTORY_CAPACITY)h->count++;
}
int fusion_history_delta(const fusion_history_t *h,uint64_t tick,double *e,double *n,double *gyro)
{
  if(!h || h->count<2 || !e || !n || !gyro)return 0;
  const fusion_history_record_t *first=at(h,0),*last=at(h,h->count-1U);
  if(tick<first->tick_us || tick>last->tick_us || last->tick_us-tick>500000U)return 0;
  unsigned lo=0,hi=h->count-1U;
  /* At most six comparisons for the fixed64 records. */
  for(unsigned steps=0;steps<6U && hi-lo>1U;++steps) {
    unsigned mid=(lo+hi)/2U;
    if(at(h,mid)->tick_us<=tick)lo=mid;else hi=mid;
  }
  const fusion_history_record_t *a=at(h,lo),*b=at(h,hi);
  if(b->tick_us<=a->tick_us)return 0;
  double fraction=(double)(tick-a->tick_us)/(double)(b->tick_us-a->tick_us);
  *e=last->east_m-(a->east_m+fraction*(b->east_m-a->east_m));
  *n=last->north_m-(a->north_m+fraction*(b->north_m-a->north_m));
  *gyro=last->gyro_deg-(a->gyro_deg+fraction*(b->gyro_deg-a->gyro_deg));return 1;
}
