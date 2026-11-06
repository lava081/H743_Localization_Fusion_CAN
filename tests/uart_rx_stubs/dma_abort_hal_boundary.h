#ifndef DMA_ABORT_HAL_BOUNDARY_H
#define DMA_ABORT_HAL_BOUNDARY_H
#include "uart_rx_hal_boundary.h"
#define __IO volatile
typedef struct {uint32_t ISR,Reserved0,IFCR;} DMA_Base_Registers;
typedef struct {uint32_t ISR,IFCR;} BDMA_Base_Registers;
typedef struct {uint32_t CCR,CNDTR,CPAR,CM0AR;} BDMA_Channel_TypeDef;
#define DMA1 ((DMA_Base_Registers *)(uintptr_t)0x40020000U)
#define DMA1_Stream0 ((DMA_Stream_TypeDef *)(uintptr_t)0x40020010U)
#define DMA1_Stream1 ((DMA_Stream_TypeDef *)(uintptr_t)0x40020028U)
#define DMA1_Stream2 ((DMA_Stream_TypeDef *)(uintptr_t)0x40020040U)
#define USART3 ((USART_TypeDef *)(uintptr_t)0x40004800U)
#define IS_DMA_STREAM_INSTANCE(x) ((x)==DMA1_Stream0 || (x)==DMA1_Stream1 || (x)==DMA1_Stream2)
#define IS_BDMA_CHANNEL_INSTANCE(x) 0
#define IS_DMA_DMAMUX_ALL_INSTANCE(x) 0
#define DMA_IT_DME 0x2U
#define DMA_IT_TE 0x4U
#define DMA_IT_HT 0x8U
#define DMA_IT_TC 0x10U
#define DMA_IT_FE 0x80U
#define DMA_FLAG_FEIF0_4 0x1U
#define DMA_FLAG_DMEIF0_4 0x4U
#define DMA_FLAG_TEIF0_4 0x8U
#define DMA_FLAG_HTIF0_4 0x10U
#define DMA_FLAG_TCIF0_4 0x20U
#define DMA_SxCR_DIR (3U<<6)
#define DMA_SxCR_CIRC (1U<<8)
#define DMA_SxCR_PSIZE (3U<<11)
#define DMA_SxCR_MSIZE (3U<<13)
#define DMA_SxCR_CT (1U<<19)
#define DMA_SxCR_DBM (1U<<18)
#define DMA_SxCR_PFCTRL (1U<<5)
#define DMA_SxCR_PBURST (3U<<21)
#define DMA_SxCR_MBURST (3U<<23)
#define DMA_SxFCR_DMDIS (1U<<2)
#define HAL_DMA_ERROR_NONE 0U
#define HAL_DMA_ERROR_TE 1U
#define HAL_DMA_ERROR_FE 2U
#define HAL_DMA_ERROR_DME 4U
#define HAL_DMA_ERROR_NO_XFER 0x40U
#define HAL_DMA_STATE_ERROR 3U
#define HAL_UART_ERROR_FE 4U
#define BDMA_CCR_EN 1U
#define BDMA_CCR_TCIE 2U
#define BDMA_CCR_HTIE 4U
#define BDMA_CCR_TEIE 8U
#define BDMA_CCR_CIRC 0x20U
#define BDMA_CCR_DBM 0x8000U
#define BDMA_CCR_CT 0x10000U
#define BDMA_IFCR_CGIF0 1U
#define BDMA_FLAG_TC0 2U
#define BDMA_FLAG_HT0 4U
#define BDMA_FLAG_TE0 8U
#define BDMA_ISR_GIF0 1U
#define BDMA_ISR_TCIF0 2U
#define BDMA_ISR_HTIF0 4U
#define BDMA_ISR_TEIF0 8U
#define BDMA_IFCR_CGIF0 1U
#define DMAMUX_CxCR_SOIE 0x100U
#define DMAMUX_RGxCR_OIE 0x100U
#define __HAL_UNLOCK(h) ((h)->Lock=HAL_UNLOCKED)
static void dma_disable_boundary(DMA_HandleTypeDef *);
#define __HAL_DMA_DISABLE(h) dma_disable_boundary(h)
#define __HAL_DMA_GET_IT_SOURCE(h,i) ((i)==DMA_IT_FE?((h)->Instance->FCR&(i)):((h)->Instance->CR&(i)))
#define __HAL_DMA_DISABLE_IT(h,i) ((i)==DMA_IT_FE?((h)->Instance->FCR&=~(i)):((h)->Instance->CR&=~(i)))
#define DMA1_Stream1_IRQn 12
HAL_StatusTypeDef HAL_DMA_PollDirectRxAbort(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_PollReceiveAbort(UART_HandleTypeDef *);
#endif
