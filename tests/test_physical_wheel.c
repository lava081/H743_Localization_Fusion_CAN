#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "physical_wheel_speed.h"

uint32_t host_irq_mask;
volatile uint32_t g_boot_fault_code, g_boot_hal_status, g_boot_dma_error;
static uint32_t tick;
static uint64_t clock_us;
uint32_t HAL_GetTick(void) { return tick; }
static uint64_t event_clock(void){return clock_us;}

static void period(uint32_t left_width, uint32_t right_width)
{
  uint16_t samples[200];
  for (uint32_t n = 0; n < 100U; n++) {
    samples[2U * n] = n < left_width ? 1500U : 1000U;
    samples[2U * n + 1U] = n < right_width ? 1500U : 1000U;
  }
  PhysicalWheelSpeed_ProcessDMA(samples, 200U);
  tick++;
}
static PhysicalWheelSpeed read_latest(void)
{
  PhysicalWheelSpeed out;
  PhysicalWheelSpeed_Update(tick);
  PhysicalWheelSpeed_GetLatest(tick, &out);
  return out;
}
static void reset(void) { tick = 0U; host_irq_mask = 0U; PhysicalWheelSpeed_HostReset(); }

/* 160 encoded pulses/s represents one wheel revolution/s, not 80/s
 * and not a count of the high/low framing edges of each encoded pulse.
 * Pulses straddle arbitrary DMA chunks; extra marker/glitch edges must not
 * double the inferred frequency. Expected distance uses independent geometry. */
static void revolution_ms(unsigned *sample_index, unsigned reverse, unsigned noise)
{
  uint16_t samples[200];
  for(unsigned j=0;j<100U;++j) {
    unsigned phase=(*sample_index)++%625U;
    unsigned left=reverse?20U:10U,right=reverse?10U:20U;
    samples[2U*j]=phase<left?1500U:1000U;
    samples[2U*j+1U]=phase<right?1500U:1000U;
    if(noise && phase>=300U && phase<445U) samples[2U*j]=samples[2U*j+1U]=1500U;
    if(noise && phase==500U) samples[2U*j]=samples[2U*j+1U]=1500U;
  }
  PhysicalWheelSpeed_ProcessDMA(samples,200U);tick++;
}
static void test_one_revolution_distance(void)
{
  const double circumference=3.14159265358979323846*.650;
  for(unsigned reverse=0;reverse<2U;++reverse)for(unsigned noise=0;noise<2U;++noise) {
    reset();unsigned index=0;
    for(unsigned ms=0;ms<100U;++ms)revolution_ms(&index,reverse,noise);
    double distance=0;
    for(unsigned ms=0;ms<1000U;++ms) {
      revolution_ms(&index,reverse,noise);PhysicalWheelSpeed p=read_latest();
      assert(p.physical_valid && p.fl_frequency_millihz==160000U && p.fr_frequency_millihz==160000U);
      assert(p.fl_rpm_milli==(reverse?-60000:60000));
      assert(p.fr_rpm_milli==(reverse?-60000:60000));
      distance+=p.physical_vehicle_speed_mps*.001;
    }
    assert(fabs(distance-(reverse?-circumference:circumference))<.00001);
  }
}

int main(void)
{
  /* Production ADC intervals retain 64-bit sample indices across 32-bit wrap.
   * A decaying estimate ends at the last acquired sample, never the next one. */
  reset();PhysicalWheelSpeed_SetClock(event_clock);
  uint64_t origin=UINT64_C(9000000),seed=UINT32_MAX-199U;
  PhysicalWheelSpeed_HostTimeline(origin,seed);
  for(unsigned i=0;i<5;++i){clock_us=origin+(seed+(i+1U)*100U)*10U;period(10,20);}
  PhysicalWheelSpeed timed=read_latest();
  assert(timed.physical_valid && timed.timing.event_time_valid);
  assert(timed.pulse_count_fl==5&&timed.pulse_count_fr==5&&timed.receive_time_valid);
  assert(timed.timing.source_sequence==seed+500U && timed.timing.source_sequence>UINT32_MAX);
  assert(timed.timing.interval_start_tick_us<timed.timing.interval_end_tick_us);
  assert(timed.timing.interval_end_tick_us<=clock_us);
  for(unsigned i=0;i<2;++i){clock_us+=1000;period(0,0);}
  timed=read_latest();
  assert(timed.timing.interval_end_tick_us==clock_us);
  assert(timed.timing.receive_tick_us==clock_us && !timed.timing.physical_event_verified);
  tick+=PHYSICAL_WHEEL_DMA_TIMEOUT_MS+1U;
  for(unsigned i=0;i<3;++i){clock_us+=1000;period(10,20);}
  PhysicalWheelSpeed recovered=read_latest();
  assert(recovered.physical_valid && !recovered.timing.event_time_valid);
  assert(recovered.timing.source_epoch!=timed.timing.source_epoch);
  assert(recovered.pulse_count_fl==3&&recovered.pulse_count_fr==3);
  reset();PhysicalWheelSpeed_HostTimeline(UINT64_C(100000000),0);
  clock_us=1000;
  for(unsigned i=0;i<5;++i)period(10,20);
  timed=read_latest();
  assert(timed.physical_valid && !timed.timing.event_time_valid);
  assert(!timed.timing.interval_start_tick_us && !timed.timing.interval_end_tick_us);
  PhysicalWheelSpeed_SetClock(NULL);
  test_one_revolution_distance();
  reset();
  assert(!read_latest().physical_valid);
  for (unsigned i = 0; i < 5; i++) period(10U, 20U);
  PhysicalWheelSpeed out = read_latest();
  assert(out.physical_valid && !out.single_wheel_mode && !out.direction_mismatch);
  assert(fabsf(out.physical_vehicle_speed_mps - 12.762720155F) < 0.00001F);
  assert(out.fl_frequency_millihz == 1000000U && out.fl_rpm_milli == 375000);
  assert(out.timestamp_ms == 4U && out.age_ms_fl < 2U);
  assert(out.pulse_count_fl==5&&out.pulse_count_fr==5&&!out.receive_time_valid);
  PhysicalWheelSpeed original;PhysicalWheelSpeed_GetObservation(&original);
  tick+=PHYSICAL_WHEEL_DMA_TIMEOUT_MS+1;
  PhysicalWheelSpeed repeated;PhysicalWheelSpeed_GetObservation(&repeated);
  assert(repeated.timing.source_sequence==original.timing.source_sequence&&repeated.wheel_fl_mps==original.wheel_fl_mps);
  tick-=PHYSICAL_WHEEL_DMA_TIMEOUT_MS+1;
  host_irq_mask = 1U; out = read_latest(); assert(host_irq_mask == 1U); host_irq_mask = 0U;
  tick += PHYSICAL_WHEEL_DMA_TIMEOUT_MS;
  out = read_latest(); assert(!out.physical_valid);
  /* Restart must not derive a period across the DMA outage or retain direction. */
  period(20U, 10U); out = read_latest(); assert(!out.physical_valid);
  period(20U, 10U); out = read_latest(); assert(!out.physical_valid);
  period(20U, 10U); out = read_latest(); assert(out.physical_valid && out.physical_vehicle_speed_mps < 0.0F);
  /* Direction changes are invalid until all three confirmation pulses arrive. */
  period(10U, 20U); out = read_latest(); assert(!out.physical_valid);
  period(10U, 20U); out = read_latest(); assert(!out.physical_valid);
  period(10U, 20U); out = read_latest(); assert(out.physical_valid && out.physical_vehicle_speed_mps > 0.0F);
  HAL_ADC_ErrorCallback(PhysicalWheelSpeed_ADC_Handle());
  PhysicalWheelSpeed_GetObservation(&repeated);
  assert(!repeated.timing.source_sequence&&!repeated.wheel_valid_fl&&!repeated.receive_time_valid);
  out = read_latest(); assert(!out.physical_valid);
  for (unsigned i = 0; i < 3; i++) period(10U, 20U);
  assert(read_latest().physical_valid);
  PhysicalWheelSpeed_ProcessDMA(NULL, 200U); assert(!read_latest().physical_valid);
  uint16_t odd[3] = {1500U, 1500U, 1500U};
  PhysicalWheelSpeed_ProcessDMA(odd, 3U); assert(!read_latest().physical_valid);
  reset();
  for (unsigned i = 0; i < 5; i++) period(10U, 10U);
  out = read_latest(); assert(out.direction_mismatch && !out.physical_valid && out.physical_vehicle_speed_mps == 0.0F);
  reset();
  for (unsigned i = 0; i < 5; i++) period(10U, 0U);
  out = read_latest(); assert(out.physical_valid && out.single_wheel_mode && out.wheel_valid_fl && !out.wheel_valid_fr);
  for (unsigned i = 0; i < 500; i++) period(0U, 0U);
  out = read_latest();
  assert(out.physical_valid && out.physical_vehicle_speed_mps > 0.0F && out.physical_vehicle_speed_mps < 0.026F);
  for (unsigned i = 0; i < 501; i++) period(0U, 0U);
  out = read_latest(); assert(!out.physical_valid);
  reset();
  for (unsigned i = 0; i < 5; i++) period(3U, 3U);
  assert(!read_latest().physical_valid);
  reset(); tick = UINT32_MAX - 3U;
  for (unsigned i = 0; i < 5; i++) period(10U, 20U);
  assert(read_latest().physical_valid);
  puts("physical wheel regressions: SI scale, directions, DMA loss/recovery, pulse loss, single wheel, wrap passed");
  return 0;
}
