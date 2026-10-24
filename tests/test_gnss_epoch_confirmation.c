/* Field regression: 1 Hz GNSS epochs arrive about 100 ms after measurement.
 * Exercise the actual production pipeline; only sensor/clock ports are fake. */
#define main existing_static_suite_main
#include "test_static_stability.c"
#undef main
static uint8_t clock_mode,secondary;
static uint32_t counter_domain,source_domain[2];
static uint64_t sequence[2];
static void epoch_clock(fusion_timing_snapshot_t *t)
{t->evaluation_tick_us=(uint64_t)tick*1000;t->evaluation_time_valid=1;t->counter_epoch=counter_domain;}
static int measurement_clock(unsigned source,uint32_t tow,uint64_t now,uint64_t *result)
{
 (void)now;if(!clock_mode || (source && secondary==1))return 0;
 *result=clock_mode==3?(uint64_t)tow*1000+10000:(uint64_t)tow*1000-(clock_mode==2?600000:clock_mode==4?0:100000);
 return 1;
}
static void init_case(uint8_t mode,uint8_t b)
{
 reset();clock_mode=mode;secondary=b;counter_domain=1;source_domain[0]=source_domain[1]=1;
 sequence[0]=sequence[1]=0;fusion_pipeline_set_time_interfaces(epoch_clock,measurement_clock);
}
static void observation(unsigned id,double east,float hacc)
{
 gnss_sample_t saved=gnss[0];feed_fix(east,0);gnss[0].rtk_status=2;
 gnss[0].horizontal_accuracy_m=hacc;gnss[0].source_epoch=source_domain[id];
 gnss[0].source_sequence=++sequence[id];gnss[0].itow_ms=tick;
 gnss[0].receive_tick_us=(uint64_t)tick*1000;gnss[0].receive_time_valid=1;
 if(id){gnss[1]=gnss[0];gnss[0]=saved;}
}
static void seconds(unsigned duration,double east,float hacc)
{
 for(unsigned k=0;k<duration*100;k++){
  if(k%100==0)observation(0,east,hacc);
  if(secondary && k%100==12)observation(1,east,hacc);
  step(0,0,0,1,1);
 }
}
static void degraded(void)
{
 seconds(5,0,.707F);assert(fusion_navigation_diag()->static_hold);
 seconds(80,7,.15F);assert(fusion_navigation_diag()->static_degraded && !pose().absolute_position_valid);
}
static void test_field_confirmation(void)
{
 for(unsigned mode=0;mode<2;mode++)for(unsigned b=0;b<3;b++){
  init_case((uint8_t)mode,(uint8_t)b);degraded();
  uint32_t count=fusion_navigation_diag()->position_corrections;
  seconds(4,7,.09F);assert(fusion_navigation_diag()->position_corrections==count);
  seconds(12,7,.09F);
  assert(pose().position_valid && pose().absolute_position_valid);
  assert(!fusion_navigation_diag()->static_degraded && !fusion_navigation_diag()->limit_exceeded);
  assert(fusion_navigation_diag()->position_corrections>count);
  assert(fusion_navigation_diag()->position_corrections<=sequence[0]+sequence[1]);
  printf("1Hz field confirmation mode%u B%u corrections%u rejects%u\n",mode,b,
    fusion_navigation_diag()->position_corrections,fusion_navigation_diag()->rejected_gnss);
 }
}
static void test_cached_source_and_true_stale(void)
{
 init_case(1,0);seconds(8,0,.05F);
 observation(0,0,.05F);step(0,0,0,1,1);
 uint32_t count=fusion_navigation_diag()->position_corrections,rejects=fusion_navigation_diag()->rejected_gnss;
 uint64_t aid=pose().timing.gnss_aid.source_sequence;
 for(unsigned k=0;k<140;k++){
  step(0,0,0,1,1);assert(pose().absolute_position_valid);
  assert(fusion_navigation_diag()->position_corrections==count);
  assert(fusion_navigation_diag()->rejected_gnss==rejects);
  assert(pose().timing.gnss_aid.source_sequence==aid);
 }
 for(unsigned k=0;k<20;k++)step(0,0,0,1,1);
 assert(!pose().absolute_position_valid && fusion_navigation_diag()->position_corrections==count);
}
static void test_new_untransportable_epochs(void)
{
 for(unsigned mode=2;mode<=3;mode++){
  init_case((uint8_t)mode,0);seconds(2,0,.05F);
  uint32_t count=fusion_navigation_diag()->position_corrections;
  observation(0,0,.05F);step(0,0,0,1,1);
  uint32_t rejects=fusion_navigation_diag()->rejected_gnss;
  for(unsigned k=0;k<90;k++)step(0,0,0,1,1);
  assert(fusion_navigation_diag()->rejected_gnss==rejects);
  assert(fusion_navigation_diag()->position_corrections==count && !pose().absolute_position_valid);
 }
}
static void test_confirmation_discontinuities(void)
{
 for(unsigned reason=0;reason<4;reason++){
  init_case(1,0);degraded();seconds(4,7,.09F);
  uint32_t count=fusion_navigation_diag()->position_corrections;
  if(reason==0){source_domain[0]++;seconds(4,7,.09F);}
  else if(reason==1){
   observation(0,7,.09F);gnss[0].rtk_status=0;step(0,0,0,1,1);
   /* Reasserting the same invalid epoch is not a new independent fix. */
   gnss[0].rtk_status=2;for(unsigned k=0;k<99;k++)step(0,0,0,1,1);
   seconds(4,7,.09F);
  }else if(reason==2){
   /* New producer publication carrying duplicate GPS epoch must be rejected. */
   uint32_t old_tow=gnss[0].itow_ms;observation(0,7,.09F);gnss[0].itow_ms=old_tow;
   step(0,0,0,1,1);uint32_t rejects=fusion_navigation_diag()->rejected_gnss;
   for(unsigned k=0;k<99;k++)step(0,0,0,1,1);
   assert(fusion_navigation_diag()->rejected_gnss==rejects);seconds(4,7,.09F);
  }else{
   /* Counter domain change invalidates cached source and its old aid time. */
   counter_domain++;step(0,0,0,1,1);assert(!pose().timing.gnss_aid.source_sequence);
   for(unsigned k=0;k<99;k++)step(0,0,0,1,1);
   seconds(4,7,.09F);
  }
  printf("discontinuity reason%u before%u after%u valid%u\n",reason,count,fusion_navigation_diag()->position_corrections,pose().absolute_position_valid);
  assert(fusion_navigation_diag()->position_corrections==count && !pose().absolute_position_valid);
  seconds(8,7,.09F);assert(pose().absolute_position_valid);
 }
}
static void test_order_watermark(void)
{
 init_case(1,0);seconds(8,0,.05F);
 uint64_t highest=sequence[0];uint32_t tow=gnss[0].itow_ms;
 observation(0,0,.05F);gnss[0].source_sequence=highest-1;gnss[0].itow_ms=tow-1000;
 step(0,0,0,1,1);assert(!pose().absolute_position_valid);
 uint32_t count=fusion_navigation_diag()->position_corrections;
 /* Replaying the last admitted epoch cannot erase a higher watermark. */
 gnss[0].source_sequence=highest;gnss[0].itow_ms=tow;step(0,0,0,1,1);
 assert(!pose().absolute_position_valid && fusion_navigation_diag()->position_corrections==count);
 /* Sequence reset without a source epoch change cannot enter legacy mode. */
 observation(0,0,.05F);gnss[0].source_sequence=0;step(0,0,0,1,1);
 assert(!pose().absolute_position_valid && fusion_navigation_diag()->position_corrections==count);
 seconds(8,0,.05F);assert(pose().absolute_position_valid);
}
static void recovery_epoch(double east,uint8_t moving)
{observation(0,east,.05F);step(moving?1:0,0,0,1,1);}
static void test_recovery_interruptions(void)
{
 for(unsigned far=0;far<2;far++)for(unsigned reason=0;reason<7;reason++){
  /* Zero-delay known epochs isolate confirmation reset from the history,
   * freshness and inter-epoch-gap gates. All recovery epochs are 10 ms apart. */
  init_case(4,0);seconds(8,0,.05F);
  observation(0,0,.05F);gnss[0].rtk_status=0;
  if(far){step(1,0,0,0,1);assert(!pose().absolute_position_valid);}
  else step(0,0,0,1,1);
  double east=far?120.0:0.0;unsigned required=far?5:3;
  for(unsigned k=0;k<required-1;k++)recovery_epoch(east,(uint8_t)far);
  assert(!pose().absolute_position_valid);
  assert(fusion_navigation_diag()->recovery_count==required-1);
  uint32_t count=fusion_navigation_diag()->position_corrections;
  if(reason==0)source_domain[0]++;
  else if(reason==1){counter_domain++;step(far?1:0,0,0,1,1);}
  else if(reason==6){step(far?1:0,0,0,0,1);}
  else {
   observation(0,east,.05F);
   if(reason==2)gnss[0].rtk_status=0;
   if(reason==3)clock_mode=2;
   if(reason==4)clock_mode=3;
   if(reason==5)gnss[0].itow_ms-=10;
   step(far?1:0,0,0,1,1);clock_mode=4;
  }
  for(unsigned k=0;k<required-1;k++){
   recovery_epoch(east,(uint8_t)far);assert(fusion_navigation_diag()->position_corrections==count);
   assert(!pose().absolute_position_valid);
  }
  recovery_epoch(east,(uint8_t)far);assert(pose().absolute_position_valid);
  assert(fusion_navigation_diag()->position_corrections==count+1);
 }
}
int main(void)
{
 test_field_confirmation();test_cached_source_and_true_stale();test_new_untransportable_epochs();
 test_confirmation_discontinuities();test_order_watermark();test_recovery_interruptions();
 puts("Production GNSS independent-epoch health/transport/confirmation regressions passed");return 0;
}
