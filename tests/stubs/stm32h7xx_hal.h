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
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;

#define DISABLE 0U
#define GPIOB ((void *)(uintptr_t)2U)
#define GPIO_PIN_8 (1U << 8)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)

extern uint32_t host_irq_mask;
static inline uint32_t __get_PRIMASK(void) { return host_irq_mask; }
static inline void __disable_irq(void) { host_irq_mask = 1U; }
static inline void __enable_irq(void) { host_irq_mask = 0U; }
static inline void HAL_GPIO_Init(void *gpio, const GPIO_InitTypeDef *config) { (void)gpio; (void)config; }
static inline void HAL_NVIC_SetPriority(uint32_t irq, uint32_t priority, uint32_t subpriority) { (void)irq; (void)priority; (void)subpriority; }
static inline void HAL_NVIC_EnableIRQ(uint32_t irq) { (void)irq; }

uint32_t HAL_GetTick(void);
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *handle);
#endif
