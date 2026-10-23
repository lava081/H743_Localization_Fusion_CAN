#include "main.h"
#include "pps_pa15.h"
static TIM_HandleTypeDef capture_timer;
static volatile pps_time_state_t state;
static uint32_t initializations;
static volatile uint32_t counter_high;
static volatile uint64_t last_capture64;
static volatile uint8_t capture64_valid;
void pps_pa15_init(void)
{
  RCC_ClkInitTypeDef clocks = {0};
  GPIO_InitTypeDef gpio = {0};
  TIM_IC_InitTypeDef input = {0};
  uint32_t latency = 0U, clock;
  HAL_NVIC_DisableIRQ(TIM2_IRQn);
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = 0U; TIM2->DIER = 0U;
  counter_high=0U;last_capture64=0;capture64_valid=0;
  pps_time_init(&state, ++initializations);
  HAL_RCC_GetClockConfig(&clocks, &latency);
  clock = HAL_RCC_GetPCLK1Freq();
  if (clocks.APB1CLKDivider == RCC_APB1_DIV1 ||
      clocks.APB1CLKDivider == RCC_APB1_DIV2 ||
      ((RCC->CFGR & RCC_CFGR_TIMPRE) && clocks.APB1CLKDivider == RCC_APB1_DIV4))
    clock = HAL_RCC_GetHCLKFreq();
  else clock *= (RCC->CFGR & RCC_CFGR_TIMPRE) ? 4U : 2U;
  if (clock < 1000000U || clock % 1000000U || clock / 1000000U > 65536U) return;
  __HAL_RCC_GPIOA_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_15; gpio.Mode = GPIO_MODE_AF_PP; gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW; gpio.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &gpio);
  capture_timer = (TIM_HandleTypeDef){0};
  capture_timer.Instance = TIM2;
  capture_timer.Init.Prescaler = clock / 1000000U - 1U;
  capture_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
  capture_timer.Init.Period = UINT32_MAX;
  capture_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  capture_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&capture_timer) != HAL_OK) return;
  input.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  input.ICSelection = TIM_ICSELECTION_DIRECTTI;
  input.ICPrescaler = TIM_ICPSC_DIV1; input.ICFilter = 0U;
  if (HAL_TIM_IC_ConfigChannel(&capture_timer, &input, TIM_CHANNEL_1) != HAL_OK) return;
  __HAL_TIM_SET_COUNTER(&capture_timer, 0U);
  __HAL_TIM_CLEAR_FLAG(&capture_timer, TIM_FLAG_CC1 | TIM_FLAG_CC1OF | TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  /* New low-priority IRQ; existing DMA/UART/ADC/CAN priorities are untouched. */
  HAL_NVIC_SetPriority(TIM2_IRQn, 6U, 0U);
  state.timer_ready = 1U;
  if (HAL_TIM_IC_Start_IT(&capture_timer, TIM_CHANNEL_1) != HAL_OK) {
    state.timer_ready = 0U; return;
  }
  /* One additional constant-time IRQ event per 2^32 us, not a periodic tick.
   * The existing TIM2 IRQ priority and all control/sensor IRQs are unchanged. */
  __HAL_TIM_ENABLE_IT(&capture_timer,TIM_IT_UPDATE);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
}
void pps_pa15_irq(void)
{
  uint32_t flags = TIM2->SR;
  if (flags&TIM_SR_UIF) {
    TIM2->SR=~TIM_SR_UIF;
    ++counter_high;
  }
  if (!(flags & TIM_SR_CC1IF)) return;
  /* CCR1 read acknowledges CC1IF. No loop, HAL dispatch, formatting or I/O.
   * CC1OF explicitly records lost/overwritten captures; count is serviced
   * captures, never a guarantee of every physical edge under overload. */
  uint32_t capture = TIM2->CCR1;
  uint32_t now_us = TIM2->CNT;
  uint32_t tick = HAL_GetTick();
  /* Also sample after CCR1: an overwrite between the first SR read and
   * CCR1 read must not silently look like an intact interval. */
  uint8_t over = ((flags | TIM2->SR) & TIM_SR_CC1OF) != 0U;
  if (over) TIM2->SR = ~TIM_SR_CC1OF;
  /* Extend the actual CCR edge, not the IRQ time. A wrap may occur after
   * the first SR read; pending UIF belongs to the next high word. */
  uint32_t high=counter_high;
  if(TIM2->SR&TIM_SR_UIF){++high;now_us=TIM2->CNT;}
  uint64_t edge64=0;
  capture64_valid=pps_time_extend_capture(high,capture,now_us,&edge64);
  last_capture64=edge64;
  pps_time_capture(&state, tick, capture, now_us, over);
}
void pps_pa15_snapshot(pps_time_snapshot_t *out)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  /* Fixed scalar copy; string formatting happens after interrupts resume. */
  pps_time_snapshot(&state, HAL_GetTick(), TIM2->CNT, out);
  if (!key) __enable_irq();
}
uint64_t pps_pa15_clock_us(void)
{
  uint32_t key=__get_PRIMASK();
  __disable_irq();
  uint32_t high=counter_high,low=TIM2->CNT;
  /* Account for an update pending while IRQs are masked. Read CNT again so
   * a rollover between the first CNT read and UIF test cannot add 2^32 twice.
   * We do not acknowledge UIF: the ISR remains its only software owner. */
  if (TIM2->SR&TIM_SR_UIF) { ++high;low=TIM2->CNT; }
  uint64_t value=((uint64_t)high<<32)|low;
  if (!key) __enable_irq();
  return value;
}
uint8_t pps_pa15_clock_ready(void)
{ return state.timer_ready; }

void pps_pa15_event_snapshot(pps_pa15_event_t *out)
{
  if(!out)return;
  uint32_t key=__get_PRIMASK();__disable_irq();
  out->capture_tick_us=last_capture64;out->sequence=state.count;
  out->overcapture=state.overcapture;out->event_valid=state.timer_ready && state.seen && capture64_valid;
  if(!key)__enable_irq();
}
