#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "runtime_tx_generation.h"
typedef struct {uint8_t kind;uint16_t bytes;uint32_t due,period,sent,skipped;} report_t;
static runtime_tx_queue_t q;static runtime_tx_generation_t g;
static uint8_t bytes[1280];static uint32_t completed[256];static uint64_t done_us;
static void pump(uint32_t now){
 if(q.in_flight && done_us<=now*1000ULL){completed[q.slots[q.tail].kind]++;runtime_tx_complete(&q,1);}
 runtime_tx_generation_admit(&g,&q,now);
 if(!q.in_flight){const runtime_tx_slot_t *s=runtime_tx_front(&q,now);if(s){runtime_tx_mark_started(&q);done_us=now*1000ULL+s->length*10ULL;}}
}
static int ready(size_t n,uint32_t now){return !g.pending&&runtime_tx_report_ready(&q,n,now);}
static int send(report_t *r,uint32_t now){
 if(!ready(r->bytes,now))return 0;
 assert(runtime_tx_push_tagged(&q,bytes,r->bytes,now,0,r->kind));r->sent++;return 1;
}
static void run(unsigned pause){
 runtime_tx_init(&q,0);memset(&g,0,sizeof(g));memset(completed,0,sizeof(completed));done_us=0;
 /* Actual production phases; schema worst-case frame bytes (new DUAL includes
  * raw diagnostics). 14Hz ACK is the measured live relay load rounded upward. */
 report_t d[]={{4,137,15,50,0,0},{7,125,225,1000,0,0},{8,84,325,1000,0,0},
  {9,180,425,1000,0,0},{14,114,525,1000,0,0},{6,213,625,1000,0,0},
  {10,137,725,1000,0,0},{5,280,925,1000,0,0},{1,141,825,1000,0,0}};
 report_t status={247,99,250,500,0,0},gga={246,226,750,1000,0,0};
 report_t ack={245,61,20,70,0,0},clock={12,231,1,100,0,0};
 uint32_t nextloc=50,nextprobe=40,locskip=0,probes=0;uint8_t probe_pending=0;
 for(uint32_t now=0;now<11000;now++){
  if(pause&&now>=1000&&now<1900)continue;
  pump(now);
  if(now<10000){
   if(runtime_due(now,&nextprobe,500,NULL))probe_pending=1;
   if(probe_pending){runtime_tx_item_t p={bytes,59,241,0};if(runtime_tx_try_batch(&q,&p,1,now,1)){probe_pending=0;probes++;}}
   if((int32_t)(now-ack.due)>=0 && send(&ack,now))runtime_due(now,&ack.due,ack.period,&ack.skipped);
   if((int32_t)(now-status.due)>=0 && send(&status,now))runtime_due(now,&status.due,status.period,&status.skipped);
   if((int32_t)(now-gga.due)>=0 && send(&gga,now))runtime_due(now,&gga.due,gga.period,&gga.skipped);
   if(runtime_due(now,&nextloc,50,&locskip))assert(runtime_tx_generation_offer(&g,&q,bytes,133,bytes,516,bytes,81,now));
   if((int32_t)(now-clock.due)>=0 && send(&clock,now))runtime_due(now,&clock.due,clock.period,&clock.skipped);
   for(unsigned i=0;i<sizeof(d)/sizeof(d[0]);i++){
    pump(now);runtime_report_roll_due(now,&d[i].due,d[i].period,&d[i].skipped);
    if((int32_t)(now-d[i].due)>=0 && send(&d[i],now)){runtime_due(now,&d[i].due,d[i].period,&d[i].skipped);break;}
   }
  }
  pump(now);
 }
 printf("scenario=%s full=%u rate=%u invalid=%u stale=%u loc_skip=%u expired=%u\n",pause?"900ms-loop-stall":"normal",q.full_drops,q.rate_drops,q.invalid_drops,q.stale_drops,locskip,g.expired_generations);
 assert(!q.full_drops&&!q.rate_drops&&!q.invalid_drops&&!q.count&&!g.pending);
 for(unsigned i=0;i<sizeof(d)/sizeof(d[0]);i++){
  printf("kind=%u generated=%u completed=%u skipped=%u\n",d[i].kind,d[i].sent,completed[d[i].kind],d[i].skipped);
  assert(completed[d[i].kind]==d[i].sent);
  if(!pause)assert(d[i].sent==(d[i].kind==4?200U:10U));
 }
 report_t *other[]={&status,&gga,&ack,&clock};for(unsigned i=0;i<4;i++){
  report_t *r=other[i];printf("kind=%u generated=%u completed=%u skipped=%u\n",r->kind,r->sent,completed[r->kind],r->skipped);assert(completed[r->kind]==r->sent);
 }
 assert(completed[241]==probes);assert(completed[2]==completed[13]&&completed[2]==completed[3]);
 if(!pause)assert(completed[2]==199&&completed[241]==20&&status.sent==20&&gga.sent==10&&clock.sent==100&&ack.sent==143);
 printf("LOC=%u TIMED=%u HEAD=%u PROBE=%u\n",completed[2],completed[13],completed[3],completed[241]);
}
int main(void){run(0);run(1);return 0;}
