#include "main.h"
#include "pps_pa15.h"
#include "usbd_conf.h"
extern DMA_HandleTypeDef hdma_usart1_rx,hdma_usart2_rx,hdma_usart3_rx,hdma_uart8_rx,hdma_usart6_rx; extern UART_HandleTypeDef huart1,huart2,huart3,huart6; extern PCD_HandleTypeDef hpcd; extern volatile uint32_t hardfault_pc,hardfault_lr;
extern FDCAN_HandleTypeDef hfdcan1;
void NMI_Handler(void){} void HardFault_Handler(void){uint32_t*sp=(uint32_t*)__get_MSP();hardfault_lr=sp[5];hardfault_pc=sp[6];while(1){}} void MemManage_Handler(void){while(1){}} void BusFault_Handler(void){while(1){}} void UsageFault_Handler(void){while(1){}} void SVC_Handler(void){} void DebugMon_Handler(void){} void PendSV_Handler(void){}
void SysTick_Handler(void){HAL_IncTick();}
void DMA1_Stream0_IRQHandler(void){HAL_DMA_IRQHandler(&hdma_usart2_rx);} void DMA1_Stream1_IRQHandler(void){HAL_DMA_IRQHandler(&hdma_usart3_rx);} void DMA1_Stream2_IRQHandler(void){HAL_DMA_IRQHandler(&hdma_usart6_rx);}
void USART1_IRQHandler(void){HAL_UART_IRQHandler(&huart1);}
void USART2_IRQHandler(void){HAL_UART_IRQHandler(&huart2);}
void USART3_IRQHandler(void){HAL_UART_IRQHandler(&huart3);}
void USART6_IRQHandler(void){HAL_UART_IRQHandler(&huart6);}
void TIM2_IRQHandler(void){pps_pa15_irq();} void TIM3_IRQHandler(void){HAL_TIM_IRQHandler(&htim3);} void OTG_FS_IRQHandler(void){HAL_PCD_IRQHandler(&hpcd);}
void EXTI0_IRQHandler(void){HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);} void EXTI1_IRQHandler(void){HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);}
void FDCAN1_IT0_IRQHandler(void){HAL_FDCAN_IRQHandler(&hfdcan1);}

extern DMA_HandleTypeDef hdma_adc1; void DMA1_Stream4_IRQHandler(void){HAL_DMA_IRQHandler(&hdma_adc1);}

void DMA1_Stream5_IRQHandler(void){HAL_DMA_IRQHandler(&hdma_usart1_rx);}
