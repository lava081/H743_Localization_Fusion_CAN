#include "physical_wheel_speed.h"
#include "vehicle_wheel_config.h"
#include <string.h>
#include <math.h>
extern volatile uint32_t g_boot_fault_code,g_boot_hal_status,g_boot_dma_error;

#define ADC_SAMPLE_RATE_HZ 100000U
#define ADC_SAMPLE_PERIOD_US 10U
#define ADC_FULL_SCALE_COUNTS 4095U
#define ADC_HIGH_THRESHOLD_COUNTS 1304U
#define ADC_LOW_THRESHOLD_COUNTS 1116U
#define ADC_GLITCH_LOW_COUNTS 248U
#define PULSE_CONFIRM_SAMPLES 2U
#define PULSE_SHORT_MIN_US 50U
#define PULSE_SHORT_MAX_US 130U
#define PULSE_LONG_MIN_US 140U
#define PULSE_LONG_MAX_US 230U
#define PULSE_MARKER_MIN_US 1300U
#define PULSE_MARKER_MAX_US 1550U
#define PULSE_TIMEOUT_SAMPLES 100000U
#define DIRECTION_CONFIRM_PULSES 3U

typedef struct {
  uint32_t sample_count, last_ordinary_rising, last_period_samples, rising_sample;
  uint16_t high_peak, low_min;
  uint8_t high_state, high_candidates, low_candidates, have_last;
  uint8_t direction, direction_candidate, direction_candidate_count;
  uint8_t motion_valid;
  uint32_t pulse_count;
} decoder_t;
static ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
static TIM_HandleTypeDef htim3;
static uint16_t dma_buffer[PHYSICAL_WHEEL_ADC_DMA_SAMPLES] __attribute__((aligned(32)));
static PhysicalWheelSpeed latest;
static volatile decoder_t fl, fr;
static volatile uint32_t last_dma_ms;
static volatile uint8_t dma_seen;

enum { DIR_UNKNOWN=0, DIR_FORWARD=1, DIR_REVERSE=2 };

static void record_pulse(volatile decoder_t *d, uint32_t rising, uint32_t width_samples, uint8_t is_left)
{
  /* Reject before multiplication: a stuck-high input can span a tick wrap. */
  if (width_samples > PULSE_MARKER_MAX_US / ADC_SAMPLE_PERIOD_US) return;
  uint32_t width_us=width_samples*ADC_SAMPLE_PERIOD_US;
  uint8_t cls=0U;
  if(width_us>=PULSE_SHORT_MIN_US && width_us<=PULSE_SHORT_MAX_US) cls=1U;
  else if(width_us>=PULSE_LONG_MIN_US && width_us<=PULSE_LONG_MAX_US) cls=2U;
  else if(width_us>=PULSE_MARKER_MIN_US && width_us<=PULSE_MARKER_MAX_US) return;
  else return;
  if(d->have_last) d->last_period_samples=rising-d->last_ordinary_rising;
  d->last_ordinary_rising=rising; d->have_last=1U; d->pulse_count++;
  if(d->last_period_samples!=0U) d->motion_valid=1U;
  /* Validated installation mapping: LF SHORT=forward/LONG=reverse;
     RF LONG=forward/SHORT=reverse. */
  uint8_t requested;
  if(is_left) requested=(cls==1U)?DIR_FORWARD:DIR_REVERSE;
  else requested=(cls==2U)?DIR_FORWARD:DIR_REVERSE;
  if(d->direction_candidate==requested) { if(d->direction_candidate_count<DIRECTION_CONFIRM_PULSES)d->direction_candidate_count++; }
  else { d->direction_candidate=requested; d->direction_candidate_count=1U; }
  if(d->direction_candidate_count>=DIRECTION_CONFIRM_PULSES)d->direction=requested;
  else if(d->direction != requested)d->direction=DIR_UNKNOWN;
}

static void process_one(volatile decoder_t *d,uint16_t sample,uint8_t is_left)
{
  uint32_t now=d->sample_count++;
  if(d->have_last && (uint32_t)(now-d->last_ordinary_rising)>=PULSE_TIMEOUT_SAMPLES){d->have_last=0U;d->last_period_samples=0U;d->motion_valid=0U;d->direction=DIR_UNKNOWN;d->direction_candidate_count=0U;}
  if(d->high_state==0U){
    if(sample>=ADC_HIGH_THRESHOLD_COUNTS){if(d->high_candidates==0U)d->high_peak=sample;else if(sample>d->high_peak)d->high_peak=sample;if(d->high_candidates<PULSE_CONFIRM_SAMPLES)d->high_candidates++;if(d->high_candidates>=PULSE_CONFIRM_SAMPLES){d->high_state=1U;d->rising_sample=now-(PULSE_CONFIRM_SAMPLES-1U);d->low_candidates=0U;d->low_min=ADC_FULL_SCALE_COUNTS;}}
    else d->high_candidates=0U;
    return;
  }
  if(sample>d->high_peak)d->high_peak=sample;
  if(sample<=ADC_LOW_THRESHOLD_COUNTS && sample>=ADC_GLITCH_LOW_COUNTS){if(sample<d->low_min)d->low_min=sample;if(d->low_candidates<PULSE_CONFIRM_SAMPLES)d->low_candidates++;if(d->low_candidates>=PULSE_CONFIRM_SAMPLES){uint32_t rising=d->rising_sample;uint32_t width=now-(PULSE_CONFIRM_SAMPLES-1U)-rising;d->high_state=0U;d->high_candidates=0U;d->low_candidates=0U;record_pulse(d,rising,width,is_left);}}
  else {d->low_candidates=0U;d->low_min=ADC_FULL_SCALE_COUNTS;}
}

static void reset_decoder(void)
{
  memset(&latest, 0, sizeof(latest));
  memset((void *)&fl, 0, sizeof(fl));
  memset((void *)&fr, 0, sizeof(fr));
  last_dma_ms = 0U;
  dma_seen = 0U;
}

HAL_StatusTypeDef PhysicalWheelSpeed_Init(void)
{
#ifdef WHEEL_SPEED_HOST_TEST
  reset_decoder();
  return HAL_OK;
#else
  ADC_ChannelConfTypeDef c={0}; TIM_MasterConfigTypeDef master={0};
  RCC_ClkInitTypeDef clocks = {0};
  uint32_t flash_latency, timer_hz;
  reset_decoder();
  HAL_RCC_GetClockConfig(&clocks, &flash_latency);
  timer_hz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_TIMPRE) == 0U) {
    if (clocks.APB1CLKDivider != RCC_APB1_DIV1) timer_hz *= 2U;
  } else {
    if (clocks.APB1CLKDivider == RCC_APB1_DIV1 || clocks.APB1CLKDivider == RCC_APB1_DIV2 || clocks.APB1CLKDivider == RCC_APB1_DIV4)
      timer_hz = HAL_RCC_GetHCLKFreq();
    else timer_hz *= 4U;
  }
  if (timer_hz < ADC_SAMPLE_RATE_HZ || timer_hz % ADC_SAMPLE_RATE_HZ != 0U || timer_hz / ADC_SAMPLE_RATE_HZ > 65536U) {
    g_boot_fault_code = 0xDA18U;
    g_boot_hal_status = HAL_ERROR;
    return HAL_ERROR;
  }
  __HAL_RCC_ADC12_CLK_ENABLE(); __HAL_RCC_DMA1_CLK_ENABLE();  __HAL_RCC_TIM3_CLK_ENABLE();
  hadc1.Instance=ADC1; hadc1.Init.ClockPrescaler=ADC_CLOCK_ASYNC_DIV2; hadc1.Init.Resolution=ADC_RESOLUTION_12B; hadc1.Init.ScanConvMode=ADC_SCAN_ENABLE; hadc1.Init.EOCSelection=ADC_EOC_SEQ_CONV; hadc1.Init.ContinuousConvMode=DISABLE; hadc1.Init.NbrOfConversion=2U; hadc1.Init.ExternalTrigConv=ADC_EXTERNALTRIG_T3_TRGO; hadc1.Init.ExternalTrigConvEdge=ADC_EXTERNALTRIGCONVEDGE_RISING; hadc1.Init.ConversionDataManagement=ADC_CONVERSIONDATA_DMA_CIRCULAR; hadc1.Init.Overrun=ADC_OVR_DATA_OVERWRITTEN; hadc1.Init.LeftBitShift=ADC_LEFTBITSHIFT_NONE; hadc1.Init.OversamplingMode=DISABLE;
  if(HAL_ADC_Init(&hadc1)!=HAL_OK){g_boot_fault_code=0xDA11U;g_boot_hal_status=HAL_ERROR;return HAL_ERROR;}
  if(HAL_ADCEx_Calibration_Start(&hadc1,ADC_CALIB_OFFSET_LINEARITY,ADC_SINGLE_ENDED)!=HAL_OK){g_boot_fault_code=0xDA14U;g_boot_hal_status=HAL_ERROR;return HAL_ERROR;}
  c.Channel=ADC_CHANNEL_16;c.Rank=ADC_REGULAR_RANK_1;c.SamplingTime=ADC_SAMPLETIME_16CYCLES_5;c.SingleDiff=ADC_SINGLE_ENDED;c.OffsetNumber=ADC_OFFSET_NONE;if(HAL_ADC_ConfigChannel(&hadc1,&c)!=HAL_OK)return HAL_ERROR;
  c.Channel=ADC_CHANNEL_17;c.Rank=ADC_REGULAR_RANK_2;if(HAL_ADC_ConfigChannel(&hadc1,&c)!=HAL_OK)return HAL_ERROR;
  htim3.Instance=TIM3;htim3.Init.Prescaler=0U;htim3.Init.CounterMode=TIM_COUNTERMODE_UP;htim3.Init.Period=timer_hz / ADC_SAMPLE_RATE_HZ - 1U;htim3.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;if(HAL_TIM_Base_Init(&htim3)!=HAL_OK){g_boot_fault_code=0xDA13U;g_boot_hal_status=HAL_ERROR;return HAL_ERROR;}master.MasterOutputTrigger=TIM_TRGO_UPDATE;master.MasterSlaveMode=TIM_MASTERSLAVEMODE_DISABLE;if(HAL_TIMEx_MasterConfigSynchronization(&htim3,&master)!=HAL_OK){g_boot_fault_code=0xDA15U;g_boot_hal_status=HAL_ERROR;return HAL_ERROR;}
  hdma_adc1.Instance=DMA1_Stream4;hdma_adc1.Init.Request=DMA_REQUEST_ADC1;hdma_adc1.Init.Direction=DMA_PERIPH_TO_MEMORY;hdma_adc1.Init.PeriphInc=DMA_PINC_DISABLE;hdma_adc1.Init.MemInc=DMA_MINC_ENABLE;hdma_adc1.Init.PeriphDataAlignment=DMA_PDATAALIGN_HALFWORD;hdma_adc1.Init.MemDataAlignment=DMA_MDATAALIGN_HALFWORD;hdma_adc1.Init.Mode=DMA_CIRCULAR;hdma_adc1.Init.Priority=DMA_PRIORITY_HIGH;hdma_adc1.Init.FIFOMode=DMA_FIFOMODE_DISABLE;if(HAL_DMA_Init(&hdma_adc1)!=HAL_OK){g_boot_fault_code=0xDA12U;g_boot_hal_status=HAL_ERROR;g_boot_dma_error=HAL_DMA_GetError(&hdma_adc1);return HAL_ERROR;}__HAL_LINKDMA(&hadc1,DMA_Handle,hdma_adc1);
  if(HAL_ADC_Start_DMA(&hadc1,(uint32_t*)dma_buffer,PHYSICAL_WHEEL_ADC_DMA_SAMPLES)!=HAL_OK){g_boot_fault_code=0xDA16U;g_boot_hal_status=HAL_ERROR;return HAL_ERROR;}if(HAL_TIM_Base_Start(&htim3)!=HAL_OK){(void)HAL_ADC_Stop_DMA(&hadc1);g_boot_fault_code=0xDA17U;g_boot_hal_status=HAL_ERROR;return HAL_ERROR;}return HAL_OK;
#endif
}
void PhysicalWheelSpeed_ProcessDMA(const uint16_t *samples, uint32_t count)
{
  uint32_t now = HAL_GetTick();
  /* DMA callback work is bounded by one configured buffer; reject malformed
     calls instead of reading past the supplied interleaved channel pairs. */
  if (samples == NULL || count == 0U || count > PHYSICAL_WHEEL_ADC_DMA_SAMPLES || (count & 1U)) {
    dma_seen = 0U;
    return;
  }
  if (!dma_seen || (uint32_t)(now - last_dma_ms) > PHYSICAL_WHEEL_DMA_TIMEOUT_MS) {
    memset((void *)&fl, 0, sizeof(fl));
    memset((void *)&fr, 0, sizeof(fr));
  }
  for (uint32_t i = 0U; i < count; i += 2U) {
    process_one(&fl, samples[i], 1U);
    process_one(&fr, samples[i + 1U], 0U);
  }
  last_dma_ms = now;
  dma_seen = 1U;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h)
{
  if (h == &hadc1) PhysicalWheelSpeed_ProcessDMA(dma_buffer, PHYSICAL_WHEEL_ADC_HALF_SAMPLES);
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
  if (h == &hadc1) PhysicalWheelSpeed_ProcessDMA(&dma_buffer[PHYSICAL_WHEEL_ADC_HALF_SAMPLES], PHYSICAL_WHEEL_ADC_HALF_SAMPLES);
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h)
{
  if (h == &hadc1) dma_seen = 0U;
}

static uint32_t pulse_age(const decoder_t *d, uint32_t dma_age)
{
  if (!d->have_last) return UINT32_MAX;
  uint32_t age = (d->sample_count - d->last_ordinary_rising) / (ADC_SAMPLE_RATE_HZ / 1000U);
  return dma_age > UINT32_MAX - age ? UINT32_MAX : age + dma_age;
}

static float speed_from(const decoder_t *d)
{
  if (!d->motion_valid || !d->last_period_samples || d->direction == DIR_UNKNOWN) return 0.0F;
  /* Once the next pulse is overdue, the last period is no longer a current
     speed observation. Report a decaying upper-bound estimate until timeout;
     absent pulses must never establish a valid stationary measurement. */
  uint32_t period = d->last_period_samples;
  uint32_t elapsed = d->sample_count - d->last_ordinary_rising;
  if (elapsed > period) period = elapsed;
  /* Each accepted encoded pulse spans circumference / 160 motion events. */
  return ((float)ADC_SAMPLE_RATE_HZ / (float)period) * PHYSICAL_WHEEL_METERS_PER_PULSE *
      (d->direction == DIR_REVERSE ? -1.0F : 1.0F);
}

void PhysicalWheelSpeed_Update(uint32_t now_ms)
{
  decoder_t left, right;
  uint32_t dma_timestamp;
  uint8_t seen;
  /* Copy only the two fixed-size decoder records under IRQ masking. All
     divisions and float conversion happen after restoring the original mask. */
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  left = fl;
  right = fr;
  dma_timestamp = last_dma_ms;
  seen = dma_seen;
  if (key == 0U) __enable_irq();
  uint32_t dma_age = now_ms - dma_timestamp;
  float ls = speed_from(&left), rs = speed_from(&right);
  uint32_t age_left = pulse_age(&left, dma_age), age_right = pulse_age(&right, dma_age);
  uint8_t live = seen && dma_age <= PHYSICAL_WHEEL_DMA_TIMEOUT_MS;
  uint8_t lv = live && age_left < PHYSICAL_WHEEL_TIMEOUT_MS && left.motion_valid && left.have_last && left.direction != DIR_UNKNOWN && isfinite(ls);
  uint8_t rv = live && age_right < PHYSICAL_WHEEL_TIMEOUT_MS && right.motion_valid && right.have_last && right.direction != DIR_UNKNOWN && isfinite(rs);
  latest.timestamp_ms = dma_timestamp;
  latest.wheel_valid_fl = lv;
  latest.wheel_valid_fr = rv;
  latest.wheel_fl_mps = lv ? ls : 0.0F;
  latest.wheel_fr_mps = rv ? rs : 0.0F;
  latest.single_wheel_mode = lv != rv;
  latest.direction_mismatch = lv && rv && ((ls > 0.0F) != (rs > 0.0F));
  latest.physical_valid = (lv || rv) && !latest.direction_mismatch;
  latest.physical_vehicle_speed_mps = latest.physical_valid ? (lv && rv ? (ls + rs) * 0.5F : lv ? ls : rs) : 0.0F;
  latest.fl_frequency_millihz = lv ? (uint32_t)(100000000.0F / (float)left.last_period_samples) : 0U;
  latest.fr_frequency_millihz = rv ? (uint32_t)(100000000.0F / (float)right.last_period_samples) : 0U;
  latest.fl_rpm_milli = lv ? (int32_t)((uint64_t)latest.fl_frequency_millihz * 60U / PHYSICAL_WHEEL_PULSES_PER_REV) * (left.direction == DIR_REVERSE ? -1 : 1) : 0;
  latest.fr_rpm_milli = rv ? (int32_t)((uint64_t)latest.fr_frequency_millihz * 60U / PHYSICAL_WHEEL_PULSES_PER_REV) * (right.direction == DIR_REVERSE ? -1 : 1) : 0;
  /* Ages are relative to timestamp_ms; callers add snapshot age exactly once. */
  latest.age_ms_fl = pulse_age(&left, 0U);
  latest.age_ms_fr = pulse_age(&right, 0U);
}

void PhysicalWheelSpeed_GetLatest(uint32_t now_ms, PhysicalWheelSpeed *out)
{
  if (out == NULL) return;
  *out = latest;
  uint32_t age = now_ms - out->timestamp_ms;
  out->wheel_valid_fl = out->wheel_valid_fl && age <= PHYSICAL_WHEEL_DMA_TIMEOUT_MS &&
      out->age_ms_fl < PHYSICAL_WHEEL_TIMEOUT_MS && age < PHYSICAL_WHEEL_TIMEOUT_MS - out->age_ms_fl;
  out->wheel_valid_fr = out->wheel_valid_fr && age <= PHYSICAL_WHEEL_DMA_TIMEOUT_MS &&
      out->age_ms_fr < PHYSICAL_WHEEL_TIMEOUT_MS && age < PHYSICAL_WHEEL_TIMEOUT_MS - out->age_ms_fr;
  if (!out->wheel_valid_fl) out->wheel_fl_mps = 0.0F;
  if (!out->wheel_valid_fr) out->wheel_fr_mps = 0.0F;
  out->direction_mismatch = out->wheel_valid_fl && out->wheel_valid_fr &&
      ((out->wheel_fl_mps > 0.0F) != (out->wheel_fr_mps > 0.0F));
  out->physical_valid = (out->wheel_valid_fl || out->wheel_valid_fr) && !out->direction_mismatch;
  out->single_wheel_mode = out->physical_valid && (out->wheel_valid_fl != out->wheel_valid_fr);
  out->physical_vehicle_speed_mps = !out->physical_valid ? 0.0F :
      out->wheel_valid_fl && out->wheel_valid_fr ? 0.5F * out->wheel_fl_mps + 0.5F * out->wheel_fr_mps :
      out->wheel_valid_fl ? out->wheel_fl_mps : out->wheel_fr_mps;
}
#ifdef WHEEL_SPEED_HOST_TEST
void PhysicalWheelSpeed_HostReset(void) { reset_decoder(); }
#endif
ADC_HandleTypeDef *PhysicalWheelSpeed_ADC_Handle(void) { return &hadc1; }
DMA_HandleTypeDef *PhysicalWheelSpeed_DMA_Handle(void) { return &hdma_adc1; }
TIM_HandleTypeDef *PhysicalWheelSpeed_TIM_Handle(void) { return &htim3; }
