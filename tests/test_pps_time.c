#include "pps_time.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static pps_time_state_t state;
static pps_time_snapshot_t snap;
static int emit;
static void sample(uint32_t tick, uint32_t us)
{
  pps_time_snapshot(&state,tick,us,&snap);
  if(emit) {char line[PPS_TIME_TEXT_CAPACITY];assert(pps_time_format(line,sizeof(line),&snap)>0);fputs(line,stdout);}
}
int main(int argc,char **argv)
{
  (void)argv;emit=argc>1;
  char line[PPS_TIME_TEXT_CAPACITY];
  pps_time_init(&state,1U); state.timer_ready=1U;
  sample(0U,0U);
  assert(!snap.state.seen && !snap.state.fresh && snap.age_ms==UINT32_MAX);
  pps_time_capture(&state,0U,0U,3U,0U); sample(0U,3U);
  assert(snap.state.seen && snap.state.fresh && !snap.period_valid);
  pps_time_capture(&state,1000U,1000000U,1000005U,0U); sample(1005U,1005000U);
  assert(snap.period_valid && snap.age_ms==5U && snap.state.period_us==1000000U);
  sample(2501U,2501000U); assert(!snap.period_valid && !snap.state.fresh);
  /* Neither timer wrap may revive a stale capture. */
  sample(1000U,1000000U); assert(!snap.state.fresh);
  pps_time_capture(&state,3000U,3000000U,3000003U,0U); sample(3000U,3000010U);
  assert(snap.state.fresh && !snap.period_valid);
  pps_time_capture(&state,4000U,4000000U,4000003U,0U); sample(4000U,4000010U);
  assert(snap.period_valid);
  /* Duplicate/glitch, wrong period, overcapture and delayed ISR revoke period. */
  pps_time_capture(&state,4000U,4000100U,4000103U,0U); sample(4000U,4000110U);
  assert(!snap.period_valid && snap.state.period_reject==2U);
  pps_time_capture(&state,5000U,5000100U,5000103U,1U); sample(5000U,5000110U);
  assert(!snap.period_valid && snap.state.overcapture==1U);
  pps_time_capture(&state,6000U,6000100U,6002100U,0U); sample(6000U,6002110U);
  assert(!snap.period_valid);
  pps_time_capture(&state,7000U,7000100U,7000103U,0U); sample(7000U,7000110U);
  assert(!snap.period_valid); /* preceding delayed edge also invalidates interval */
  pps_time_capture(&state,8000U,8000100U,8000103U,0U); sample(8000U,8000110U);
  assert(snap.period_valid);
  pps_time_init(&state,2U); state.timer_ready=1U;
  /* Independent 32-bit microsecond and millisecond wraps. */
  pps_time_capture(&state,UINT32_MAX-499U,UINT32_MAX-499999U,UINT32_MAX-499995U,0U);
  pps_time_capture(&state,500U,500000U,500004U,0U); sample(510U,510000U);
  assert(snap.period_valid && snap.state.period_us==1000000U && snap.age_ms==10U);
  /* A 71-minute gap with a one-second modulo interval is still rejected. */
  pps_time_capture(&state,4296467U,1500000U,1500004U,0U); sample(4296467U,1500010U);
  assert(!snap.period_valid);
  /* Restart erases old event/period even at tick zero. */
  pps_time_init(&state,3U); sample(0U,0U);
  assert(!snap.state.seen && !snap.state.count && snap.state.init_count==3U);
  assert(pps_time_format(line,sizeof(line),&snap)>0);
  assert(strstr(line,"TIME_DIAG,ts="));
  assert(strstr(line,",source=gps_pps,utc_valid=0"));
  assert(strstr(line,"pps_age_ms=4294967295"));
  assert(pps_time_format(line,8U,&snap)==-1);
  assert(pps_time_format(NULL,sizeof(line),&snap)==-1);
  /* Maximum-width fields remain within the declared UART frame capacity. */
  snap.state=(pps_time_state_t){UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,
    UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,1U,1U,1U,1U};
  snap.ts=snap.timer_now_us=snap.age_ms=UINT32_MAX; snap.period_valid=1U;
  int n=pps_time_format(line,sizeof(line),&snap); assert(n==410);
  assert(pps_time_format(line,410U,&snap)==-1); /* NUL must fit as well. */
  assert(pps_time_format(line,sizeof(line),&snap)>0);
  unsigned commas=0U;
  for(int i=0;i<n;i++) if(line[i]==',') commas++;
  assert(commas==21U);
  assert(strstr(line,",source=gps_pps,utc_valid=0,protocol=1,")); assert(line[n-2]=='\r' && line[n-1]=='\n');
  if(!emit)printf("PPS production state/formatter: wrap, restart, stale, glitch, overcapture, delayed IRQ; maximum frame %d bytes\n",n);
  if(emit)fputs(line,stdout);else puts(line);
  return 0;
}
