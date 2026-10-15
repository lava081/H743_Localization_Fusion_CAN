#include "soft_uart_imu2.h"

#define SU_FIFO_SIZE 1024U
static volatile uint8_t fifo[SU_FIFO_SIZE];
/* Single ISR producer and single main-loop consumer. Full FIFO drops new bytes. */
static volatile uint16_t head, tail;
static volatile imu2_soft_uart_stats_t stats;
static TIM_HandleTypeDef htim6;
static volatile uint8_t receiving, bit_index, rx_byte;
static uint32_t bit_ticks, first_sample_ticks;

static uint32_t timer_clock_hz(void)
{
  RCC_ClkInitTypeDef clocks = {0};
  uint32_t latency = 0U;
  uint32_t pclk = HAL_RCC_GetPCLK1Freq();
  HAL_RCC_GetClockConfig(&clocks, &latency);
  /* STM32H7 HAL RCC_EX TIMCLKPRESCALER contract, including TIMPRE=1. */
  if (clocks.APB1CLKDivider == RCC_APB1_DIV1 ||
      clocks.APB1CLKDivider == RCC_APB1_DIV2 ||
      ((RCC->CFGR & RCC_CFGR_TIMPRE) != 0U &&
       clocks.APB1CLKDivider == RCC_APB1_DIV4)) return HAL_RCC_GetHCLKFreq();
  return pclk * ((RCC->CFGR & RCC_CFGR_TIMPRE) != 0U ? 4U : 2U);
}
static void stop_receiver(void)
{
  (void)HAL_TIM_Base_Stop_IT(&htim6);
  receiving = 0U;
}
void imu2_soft_uart_init(void)
{
  GPIO_InitTypeDef g = {0};
  uint32_t clock_hz;
  if (stats.enabled != 0U) stop_receiver();
  stats = (imu2_soft_uart_stats_t){0};
  head = tail = 0U;
  receiving = bit_index = rx_byte = 0U;
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_TIM6_CLK_ENABLE();
  g.Pin = GPIO_PIN_2; g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOE, &g);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_SET);
  g.Pin = GPIO_PIN_3; g.Mode = GPIO_MODE_IT_FALLING;
  HAL_GPIO_Init(GPIOE, &g);
  clock_hz = timer_clock_hz();
  /* PSC=0 preserves timer resolution; TIM6 has a 16-bit ARR. */
  bit_ticks = (uint32_t)(((uint64_t)clock_hz + IMU2_SOFT_UART_BAUD_RATE / 2U) /
                         IMU2_SOFT_UART_BAUD_RATE);
  first_sample_ticks = (uint32_t)(((uint64_t)clock_hz * 3U + IMU2_SOFT_UART_BAUD_RATE) /
                                  (2U * IMU2_SOFT_UART_BAUD_RATE));
  stats.timer_clock_hz = clock_hz;
  stats.bit_ticks = bit_ticks;
  if (bit_ticks < 16U || first_sample_ticks > 65536U) {
    stats.timer_errors++;
    return;
  }
  htim6 = (TIM_HandleTypeDef){0};
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0U;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = bit_ticks - 1U;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) {
    stats.timer_errors++;
    return;
  }
  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  stats.enabled = 1U;
}
void EXTI3_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_3); }
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  if (pin != GPIO_PIN_3 || stats.enabled == 0U || receiving != 0U ||
      HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3) != GPIO_PIN_RESET) return;
  receiving = 1U;
  bit_index = rx_byte = 0U;
  /* Falling start edge -> first data bit centre, 1.5 bit periods later. */
  __HAL_TIM_SET_COUNTER(&htim6, 0U);
  __HAL_TIM_SET_AUTORELOAD(&htim6, first_sample_ticks - 1U);
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
    stats.timer_errors++;
    stop_receiver();
  }
}
void TIM6_DAC_IRQHandler(void) { HAL_TIM_IRQHandler(&htim6); }
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *t)
{
  uint16_t next;
  if (t != &htim6 || receiving == 0U) return;
  if (bit_index < 8U) {
    /* The first interrupt samples bit 0 (which may be 1), not the start bit. */
    if (bit_index == 0U) __HAL_TIM_SET_AUTORELOAD(&htim6, bit_ticks - 1U);
    if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3) != GPIO_PIN_RESET)
      rx_byte |= (uint8_t)(1U << bit_index);
    bit_index++;
    return;
  }
  /* Exactly eight data samples and one stop sample; every path stops TIM6. */
  if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3) == GPIO_PIN_RESET) stats.framing_errors++;
  else {
    next = (uint16_t)((head + 1U) % SU_FIFO_SIZE);
    if (next == tail) stats.fifo_overflows++;
    else {
      fifo[head] = rx_byte;
      head = next;
      stats.rx_bytes++;
    }
  }
  stop_receiver();
}
uint16_t imu2_soft_uart_read(uint8_t *out, uint16_t max_len)
{
  uint16_t n = 0U;
  if (out == NULL) return 0U;
  while (n < max_len && tail != head) {
    out[n++] = fifo[tail];
    tail = (uint16_t)((tail + 1U) % SU_FIFO_SIZE);
  }
  return n;
}
void imu2_soft_uart_discard(void)
{
  /* Main-loop consumer only: discard the current bounded backlog in O(1). */
  tail = head;
}
void imu2_soft_uart_get_stats(imu2_soft_uart_stats_t *out)
{
  uint32_t key;
  if (out == NULL) return;
  /* Seven scalar reads; no FIFO copy or peripheral operation while masked. */
  key = __get_PRIMASK();
  __disable_irq();
  *out = stats;
  if (key == 0U) __enable_irq();
}
