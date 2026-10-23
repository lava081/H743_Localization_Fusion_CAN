#include "fusion_timing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
  fusion_history_t h;fusion_history_init(&h);double e,n,g;
  for(unsigned i=0;i<80;++i)fusion_history_push(&h,(uint64_t)i*10000,i*0.01,-i*0.02,i*0.3,1,1);
  assert(h.count==64);
  assert(fusion_history_delta(&h,650000,&e,&n,&g));
  assert(fabs(e-0.14)<1e-8 && fabs(n+0.28)<1e-8 && fabs(g-4.2)<1e-8);
  assert(fusion_history_delta(&h,655000,&e,&n,&g));assert(fabs(e-0.135)<1e-8);
  assert(!fusion_history_delta(&h,160000,&e,&n,&g)); /* outside500ms budget */
  assert(!fusion_history_delta(&h,800000,&e,&n,&g));
  fusion_history_push(&h,790000,0.8,-1.6,24,1,1);assert(h.count==64);
  assert(fusion_history_delta(&h,790000,&e,&n,&g) && fabs(e)<1e-8);
  fusion_history_push(&h,800000,0,0,0,2,1);assert(h.count==1);
  assert(!fusion_history_delta(&h,800000,&e,&n,&g));
  fusion_history_push(&h,810000,1,1,1,2,0);assert(h.count==1);
  fusion_history_push(&h,805000,2,2,2,2,1);assert(h.count==1);
  puts("fusion timing: ring wrap, finite interpolation, reverse motion, same-tick replacement and epoch/gap gates passed");
  return 0;
}
