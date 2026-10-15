#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "physical_wheel_speed.h"

uint32_t host_irq_mask;
volatile uint32_t g_boot_fault_code, g_boot_hal_status, g_boot_dma_error;
static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }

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

int main(void)
{
  reset();
  assert(!read_latest().physical_valid);
  for (unsigned i = 0; i < 5; i++) period(10U, 20U);
  PhysicalWheelSpeed out = read_latest();
  assert(out.physical_valid && !out.single_wheel_mode && !out.direction_mismatch);
  assert(fabsf(out.physical_vehicle_speed_mps - 1.245910886F) < 0.00001F);
  assert(out.fl_frequency_millihz == 1000000U && out.fl_rpm_milli == 375000);
  assert(out.timestamp_ms == 4U && out.age_ms_fl < 2U);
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
  assert(out.physical_valid && out.physical_vehicle_speed_mps > 0.0F && out.physical_vehicle_speed_mps < 0.003F);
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
