#ifndef TEST_STM32H7XX_HAL_H
#define TEST_STM32H7XX_HAL_H
#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef struct { void *Instance; } ADC_HandleTypeDef;
typedef struct { void *Instance; } DMA_HandleTypeDef;
typedef struct { void *Instance; } TIM_HandleTypeDef;
typedef struct { void *Instance; } UART_HandleTypeDef;
typedef struct { void *Instance; } IWDG_HandleTypeDef;

extern uint32_t host_irq_mask;
static inline uint32_t __get_PRIMASK(void) { return host_irq_mask; }
static inline void __disable_irq(void) { host_irq_mask = 1U; }
static inline void __enable_irq(void) { host_irq_mask = 0U; }

uint32_t HAL_GetTick(void);
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *handle);
#endif
