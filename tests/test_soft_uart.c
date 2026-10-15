#include "soft_uart_imu2.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

RCC_TypeDef test_rcc;
uint32_t test_irq_mask;
static uint32_t hclk_hz = 200000000U, apb_divider = 2U;
static TIM_HandleTypeDef *timer;
static GPIO_PinState pin_state;
static uint8_t timer_running;
static HAL_StatusTypeDef init_status = HAL_OK, start_status = HAL_OK;
uint32_t HAL_RCC_GetPCLK1Freq(void) { return hclk_hz / apb_divider; }
uint32_t HAL_RCC_GetHCLKFreq(void) { return hclk_hz; }
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *c, uint32_t *latency)
{ c->APB1CLKDivider = apb_divider; *latency = 4U; }
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *t)
{ timer = t; timer->autoreload = t->Init.Period; return init_status; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *t)
{ assert(t == timer); timer_running = start_status == HAL_OK; return start_status; }
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *t)
{ assert(t == timer); timer_running = 0U; return HAL_OK; }
GPIO_PinState HAL_GPIO_ReadPin(void *p, uint32_t pin)
{ (void)p; assert(pin == GPIO_PIN_3); return pin_state; }
void HAL_GPIO_EXTI_IRQHandler(uint16_t pin) { HAL_GPIO_EXTI_Callback(pin); }
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *t) { HAL_TIM_PeriodElapsedCallback(t); }

static void begin_byte(void)
{
  pin_state = GPIO_PIN_RESET;
  HAL_GPIO_EXTI_Callback(GPIO_PIN_3);
  assert(timer_running);
}
static void send_byte(uint8_t b, uint8_t valid_stop)
{
  begin_byte();
  for (unsigned k = 0; k < 8; k++) {
    pin_state = (b & (1U << k)) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_TIM_PeriodElapsedCallback(timer);
    assert(timer_running);
  }
  pin_state = valid_stop ? GPIO_PIN_SET : GPIO_PIN_RESET;
  HAL_TIM_PeriodElapsedCallback(timer);
  assert(!timer_running);
}
static void test_timing_and_all_bytes(void)
{
  uint8_t result;
  imu2_soft_uart_stats_t stats;
  for (unsigned timpre = 0; timpre < 2; timpre++) {
    test_rcc.CFGR = timpre ? RCC_CFGR_TIMPRE : 0U;
    for (unsigned divider = 1; divider <= 16; divider *= 2) {
      apb_divider = divider;
      imu2_soft_uart_init();
      imu2_soft_uart_get_stats(&stats);
      uint32_t expected_clock = (divider <= (timpre ? 4U : 2U)) ?
                               hclk_hz : (hclk_hz / divider) * (timpre ? 4U : 2U);
      assert(stats.enabled && stats.timer_clock_hz == expected_clock);
      assert(timer->Init.Prescaler == 0U);
      begin_byte();
      double start_s = (double)(timer->autoreload + 1U) / expected_clock;
      assert(fabs(start_s - 1.5 / IMU2_SOFT_UART_BAUD_RATE) <= 0.5 / expected_clock);
      pin_state = GPIO_PIN_SET;
      HAL_TIM_PeriodElapsedCallback(timer); /* bit 0 = 1 must advance immediately */
      double bit_s = (double)(timer->autoreload + 1U) / expected_clock;
      assert(fabs(bit_s - 1.0 / IMU2_SOFT_UART_BAUD_RATE) <= 0.5 / expected_clock);
      for (unsigned k = 1; k < 8; k++) HAL_TIM_PeriodElapsedCallback(timer);
      HAL_TIM_PeriodElapsedCallback(timer);
      assert(!timer_running && imu2_soft_uart_read(&result, 1U) == 1U && result == 0xffU);
      for (unsigned b = 0; b < 256; b++) {
        send_byte((uint8_t)b, 1U);
        assert(imu2_soft_uart_read(&result, 1U) == 1U && result == (uint8_t)b);
      }
      imu2_soft_uart_get_stats(&stats);
      assert(stats.rx_bytes == 257U && stats.framing_errors == 0U);
    }
  }
}
static void test_errors_overflow_and_reinit(void)
{
  uint8_t result[1024];
  imu2_soft_uart_stats_t stats;
  apb_divider = 2U; test_rcc.CFGR = 0U;
  imu2_soft_uart_init();
  send_byte(0xffU, 0U);
  assert(imu2_soft_uart_read(result, sizeof(result)) == 0U);
  send_byte(0x80U, 1U);
  assert(imu2_soft_uart_read(result, sizeof(result)) == 1U && result[0] == 0x80U);
  imu2_soft_uart_get_stats(&stats);
  assert(stats.framing_errors == 1U);
  for (unsigned k = 0; k < 1024; k++) send_byte((uint8_t)k, 1U);
  imu2_soft_uart_get_stats(&stats);
  assert(stats.fifo_overflows == 1U);
  assert(imu2_soft_uart_read(NULL, 1U) == 0U);
  assert(imu2_soft_uart_read(result, 0U) == 0U);
  assert(imu2_soft_uart_read(result, sizeof(result)) == 1023U);
  for (unsigned k = 0; k < 1023; k++) assert(result[k] == (uint8_t)k);
  send_byte(0xa5U, 1U);
  assert(imu2_soft_uart_read(result, 1U) == 1U && result[0] == 0xa5U);
  send_byte(0x55U, 1U);
  imu2_soft_uart_discard();
  assert(imu2_soft_uart_read(result, sizeof(result)) == 0U);
  begin_byte();
  uint32_t first_period = timer->autoreload;
  HAL_GPIO_EXTI_Callback(GPIO_PIN_3); /* a data falling edge cannot restart timing */
  assert(timer->autoreload == first_period);
  imu2_soft_uart_init();
  assert(!timer_running);
  imu2_soft_uart_get_stats(&stats);
  assert(stats.fifo_overflows == 0U && stats.framing_errors == 0U && stats.rx_bytes == 0U);
  start_status = HAL_ERROR;
  pin_state = GPIO_PIN_RESET; HAL_GPIO_EXTI_Callback(GPIO_PIN_3);
  assert(!timer_running);
  imu2_soft_uart_get_stats(&stats); assert(stats.timer_errors == 1U);
  start_status = HAL_OK;
  send_byte(0x01U, 1U);
  assert(imu2_soft_uart_read(result, 1U) == 1U && result[0] == 1U);
  init_status = HAL_ERROR;
  imu2_soft_uart_init();
  imu2_soft_uart_get_stats(&stats); assert(!stats.enabled && stats.timer_errors == 1U);
  pin_state = GPIO_PIN_RESET; HAL_GPIO_EXTI_Callback(GPIO_PIN_3);
  assert(!timer_running);
  init_status = HAL_OK; hclk_hz = 0U;
  imu2_soft_uart_init();
  imu2_soft_uart_get_stats(&stats); assert(!stats.enabled && stats.timer_errors == 1U);
  hclk_hz = 200000000U; imu2_soft_uart_init();
  test_irq_mask = 1U;
  imu2_soft_uart_get_stats(&stats); assert(test_irq_mask == 1U);
  test_irq_mask = 0U;
  imu2_soft_uart_get_stats(&stats); assert(test_irq_mask == 0U);
  imu2_soft_uart_get_stats(NULL);
}
int main(void)
{
  test_timing_and_all_bytes();
  test_errors_overflow_and_reinit();
  puts("Software UART production IRQ state machine: all regression cases passed");
  return 0;
}
