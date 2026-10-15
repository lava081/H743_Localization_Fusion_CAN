#ifndef SOFT_UART_TEST_HAL_H
#define SOFT_UART_TEST_HAL_H
#include <stddef.h>
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
typedef struct { uint32_t Prescaler, CounterMode, Period, AutoReloadPreload; } TIM_Base_InitTypeDef;
typedef struct { void *Instance; TIM_Base_InitTypeDef Init; uint32_t counter, autoreload; } TIM_HandleTypeDef;
typedef struct { uint32_t APB1CLKDivider; } RCC_ClkInitTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
typedef struct { void *Instance; } UART_HandleTypeDef;
typedef struct { void *Instance; } FDCAN_HandleTypeDef;
typedef struct { void *Instance; } IWDG_HandleTypeDef;
extern RCC_TypeDef test_rcc;
#define RCC (&test_rcc)
#define RCC_CFGR_TIMPRE 1U
#define RCC_APB1_DIV1 1U
#define RCC_APB1_DIV2 2U
#define RCC_APB1_DIV4 4U
#define RCC_APB1_DIV8 8U
#define RCC_APB1_DIV16 16U
#define GPIOE ((void *)(uintptr_t)1U)
#define TIM6 ((void *)(uintptr_t)2U)
#define GPIO_PIN_2 4U
#define GPIO_PIN_3 8U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_IT_FALLING 2U
#define GPIO_PULLUP 1U
#define GPIO_SPEED_FREQ_VERY_HIGH 1U
#define TIM_COUNTERMODE_UP 0U
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0U
#define TIM_FLAG_UPDATE 1U
#define EXTI3_IRQn 3U
#define TIM6_DAC_IRQn 6U
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM6_CLK_ENABLE() ((void)0)
#define __HAL_TIM_SET_COUNTER(t, v) ((t)->counter = (v))
#define __HAL_TIM_SET_AUTORELOAD(t, v) ((t)->autoreload = (v))
#define __HAL_TIM_CLEAR_FLAG(t, v) ((void)(t), (void)(v))
extern uint32_t test_irq_mask;
static inline uint32_t __get_PRIMASK(void) { return test_irq_mask; }
static inline void __disable_irq(void) { test_irq_mask = 1U; }
static inline void __enable_irq(void) { test_irq_mask = 0U; }
static inline void HAL_GPIO_Init(void *p, GPIO_InitTypeDef *c) { (void)p; (void)c; }
static inline void HAL_GPIO_WritePin(void *p, uint32_t pin, GPIO_PinState v) { (void)p; (void)pin; (void)v; }
static inline void HAL_NVIC_SetPriority(uint32_t i, uint32_t p, uint32_t s) { (void)i; (void)p; (void)s; }
static inline void HAL_NVIC_EnableIRQ(uint32_t i) { (void)i; }
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_RCC_GetHCLKFreq(void);
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *, uint32_t *);
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *);
GPIO_PinState HAL_GPIO_ReadPin(void *, uint32_t);
void HAL_GPIO_EXTI_IRQHandler(uint16_t);
void HAL_GPIO_EXTI_Callback(uint16_t);
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *);
#endif
