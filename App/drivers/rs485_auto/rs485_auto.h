#ifndef RS485_AUTO_H
#define RS485_AUTO_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

void rs485_auto_init(UART_HandleTypeDef *uart);
void rs485_auto_rx_byte(uint8_t byte);

#endif
