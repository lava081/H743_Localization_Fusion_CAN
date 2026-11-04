#ifndef PHYSICAL_WHEEL_SPEED_H
#define PHYSICAL_WHEEL_SPEED_H

#include "stm32h7xx_hal.h"
#include <stdint.h>
#include "fusion_timing.h"

#define PHYSICAL_WHEEL_ADC_DMA_SAMPLES 2048U
#define PHYSICAL_WHEEL_ADC_HALF_SAMPLES (PHYSICAL_WHEEL_ADC_DMA_SAMPLES / 2U)
#define PHYSICAL_WHEEL_OUTPUT_PERIOD_MS 10U
#define PHYSICAL_WHEEL_TIMEOUT_MS 1000U
/* Half-buffer completion every 5.12 ms at 100 kHz/channel. */
#define PHYSICAL_WHEEL_DMA_TIMEOUT_MS 20U

typedef struct {
  uint32_t timestamp_ms;
  fusion_input_time_t timing;
  float wheel_fl_mps;
  float wheel_fr_mps;
  uint8_t wheel_valid_fl;
  uint8_t wheel_valid_fr;
  float physical_vehicle_speed_mps;
  uint8_t physical_valid;
  uint8_t single_wheel_mode;
  uint8_t direction_mismatch;
  uint32_t age_ms_fl;
  uint32_t age_ms_fr;
  uint32_t pulse_count_fl;
  uint32_t pulse_count_fr;
  uint8_t receive_time_valid;
  int32_t fl_rpm_milli;
  int32_t fr_rpm_milli;
  uint32_t fl_frequency_millihz;
  uint32_t fr_frequency_millihz;
} PhysicalWheelSpeed;

#ifdef WHEEL_SPEED_HOST_TEST
void PhysicalWheelSpeed_HostReset(void);
void PhysicalWheelSpeed_HostTimeline(uint64_t origin,uint64_t sample_count);
#endif
void PhysicalWheelSpeed_SetClock(uint64_t (*clock)(void));
void PhysicalWheelSpeed_InvalidateTimeline(void);
HAL_StatusTypeDef PhysicalWheelSpeed_Init(void);
void PhysicalWheelSpeed_ProcessDMA(const uint16_t *samples, uint32_t count);
void PhysicalWheelSpeed_Update(uint32_t now_ms);
/* Original fixed decoder snapshot. Does not zero speed values as time passes;
 * the collector applies age/validity separately. DMA reset revokes identity. */
void PhysicalWheelSpeed_GetObservation(PhysicalWheelSpeed *out);
void PhysicalWheelSpeed_GetLatest(uint32_t now_ms, PhysicalWheelSpeed *out);
ADC_HandleTypeDef *PhysicalWheelSpeed_ADC_Handle(void);
DMA_HandleTypeDef *PhysicalWheelSpeed_DMA_Handle(void);
TIM_HandleTypeDef *PhysicalWheelSpeed_TIM_Handle(void);

#endif
