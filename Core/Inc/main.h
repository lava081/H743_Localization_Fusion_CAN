#ifndef MAIN_H
#define MAIN_H
#include "stm32h7xx_hal.h"
extern UART_HandleTypeDef huart1, huart8, huart6;
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2;
extern TIM_HandleTypeDef htim2, htim3;
extern IWDG_HandleTypeDef hiwdg1;
void Error_Handler(void);
void GPIO_Diagnostic_Sample(void);
#endif
