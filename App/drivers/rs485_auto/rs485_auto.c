#include "rs485_auto.h"
#include <string.h>

static UART_HandleTypeDef *rs485_uart;
static char test_line[64];
static uint32_t test_line_length;

void rs485_auto_init(UART_HandleTypeDef *uart)
{
  rs485_uart = uart;
  test_line_length = 0U;
}

void rs485_auto_rx_byte(uint8_t byte)
{
  if (rs485_uart == NULL || byte == '\r') {
    return;
  }
  if (byte == '\n') {
    test_line[test_line_length] = '\0';
    if (strcmp(test_line, "IMU_TEST_001") == 0) {
      static const uint8_t ack[] = "ACK\r\n";
      (void)HAL_UART_Transmit(rs485_uart, (uint8_t *)ack, sizeof(ack) - 1U, 20U);
    }
    test_line_length = 0U;
  } else if (test_line_length + 1U < sizeof(test_line)) {
    test_line[test_line_length++] = (char)byte;
  } else {
    test_line_length = 0U;
  }
}
