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
typedef struct {
  uint32_t FrameFormat, Mode, AutoRetransmission, TransmitPause, ProtocolException;
  uint32_t NominalPrescaler, NominalSyncJumpWidth, NominalTimeSeg1, NominalTimeSeg2;
  uint32_t DataPrescaler, DataSyncJumpWidth, DataTimeSeg1, DataTimeSeg2;
  uint32_t MessageRAMOffset, StdFiltersNbr, ExtFiltersNbr;
  uint32_t RxFifo0ElmtsNbr, RxFifo0ElmtSize, RxFifo1ElmtsNbr, RxBuffersNbr;
  uint32_t TxEventsNbr, TxBuffersNbr, TxFifoQueueElmtsNbr, TxElmtSize;
} FDCAN_InitTypeDef;
typedef struct { void *Instance; FDCAN_InitTypeDef Init; } FDCAN_HandleTypeDef;
typedef struct { uint32_t IdType, RxFrameType, DataLength, Identifier; } FDCAN_RxHeaderTypeDef;
typedef struct { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;
typedef uint32_t HAL_FDCAN_StateTypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;

#define DISABLE 0U
#define FDCAN1 ((void *)(uintptr_t)1U)
#define GPIOB ((void *)(uintptr_t)2U)
#define FDCAN_FRAME_CLASSIC 0U
#define FDCAN_MODE_NORMAL 0U
#define FDCAN_DATA_BYTES_8 8U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_REMOTE_FRAME 1U
#define FDCAN_DLC_BYTES_8 0x00080000U
#define FDCAN_DLC_BYTES_64 0x000F0000U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1U
#define FDCAN_RX_FIFO0 0U
#define FDCAN_FILTER_RANGE 0U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_RX_FIFO_OVERWRITE 1U
#define FDCAN_REJECT 1U
#define FDCAN_REJECT_REMOTE 1U
#define HAL_FDCAN_STATE_BUSY 2U
#define RCC_FDCANCLKSOURCE_PLL2 2U
#define RCC_PERIPHCLK_FDCAN 1U
#define GPIO_PIN_8 (1U << 8)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U
#define GPIO_AF9_FDCAN1 9U
#define FDCAN1_IT0_IRQn 0U
#define __HAL_RCC_FDCAN_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_FDCAN_CONFIG(source) ((void)(source))

extern uint32_t host_irq_mask;
static inline uint32_t __get_PRIMASK(void) { return host_irq_mask; }
static inline void __disable_irq(void) { host_irq_mask = 1U; }
static inline void __enable_irq(void) { host_irq_mask = 0U; }
static inline void HAL_GPIO_Init(void *gpio, const GPIO_InitTypeDef *config) { (void)gpio; (void)config; }
static inline void HAL_NVIC_SetPriority(uint32_t irq, uint32_t priority, uint32_t subpriority) { (void)irq; (void)priority; (void)subpriority; }
static inline void HAL_NVIC_EnableIRQ(uint32_t irq) { (void)irq; }

uint32_t HAL_GetTick(void);
uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint32_t peripheral);
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle, const FDCAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *handle, uint32_t fifo, uint32_t mode);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle, uint32_t a, uint32_t b, uint32_t c, uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t mask, uint32_t buffer);
HAL_StatusTypeDef HAL_FDCAN_DeactivateNotification(FDCAN_HandleTypeDef *handle, uint32_t mask);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *handle);
HAL_FDCAN_StateTypeDef HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *handle, FDCAN_ProtocolStatusTypeDef *status);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *handle, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo, FDCAN_RxHeaderTypeDef *header, uint8_t *data);
void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *handle);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t interrupts);
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *handle);
#endif
