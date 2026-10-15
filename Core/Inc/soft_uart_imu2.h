#ifndef SOFT_UART_IMU2_H
#define SOFT_UART_IMU2_H
#include "main.h"

#ifndef IMU2_SOFT_UART_BAUD_RATE
#define IMU2_SOFT_UART_BAUD_RATE 115200U
#endif

typedef struct {
  uint32_t rx_bytes, framing_errors, fifo_overflows, timer_errors;
  uint32_t timer_clock_hz, bit_ticks;
  uint8_t enabled;
} imu2_soft_uart_stats_t;

void imu2_soft_uart_init(void);
uint16_t imu2_soft_uart_read(uint8_t *out, uint16_t max_len);
void imu2_soft_uart_discard(void);
void imu2_soft_uart_get_stats(imu2_soft_uart_stats_t *out);
#endif
