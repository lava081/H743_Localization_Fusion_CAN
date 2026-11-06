#ifndef UART_RX_HAL_BOUNDARY_H
#define UART_RX_HAL_BOUNDARY_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK=0,HAL_ERROR=1,HAL_BUSY=2,HAL_TIMEOUT=3 } HAL_StatusTypeDef;
typedef uint32_t HAL_UART_StateTypeDef;
typedef struct {uint32_t CR1,CR2,CR3,BRR,GTPR,RTOR,RQR,ISR,ICR,RDR,TDR,PRESC;} USART_TypeDef;
typedef struct {uint32_t CR,NDTR,PAR,M0AR,M1AR,FCR;} DMA_Stream_TypeDef;
typedef struct DMA_Handle DMA_HandleTypeDef;
struct DMA_Handle {
  DMA_Stream_TypeDef *Instance;uint32_t State,Lock,ErrorCode;void *Parent;
  void (*XferCpltCallback)(DMA_HandleTypeDef *),(*XferHalfCpltCallback)(DMA_HandleTypeDef *);
  void (*XferErrorCallback)(DMA_HandleTypeDef *),(*XferAbortCallback)(DMA_HandleTypeDef *);
  void (*XferM1CpltCallback)(DMA_HandleTypeDef *),(*XferM1HalfCpltCallback)(DMA_HandleTypeDef *);
  uintptr_t StreamBaseAddress;uint32_t StreamIndex;
  struct {uint32_t CCR;} *DMAmuxChannel;
  struct {uint32_t CFR;} *DMAmuxChannelStatus;
  uint32_t DMAmuxChannelStatusMask;
  struct {uint32_t RGCR;} *DMAmuxRequestGen;
  struct {uint32_t RGCFR;} *DMAmuxRequestGenStatus;
  uint32_t DMAmuxRequestGenStatusMask;
};
typedef struct UART_Handle {
  USART_TypeDef *Instance;struct {uint32_t Parity,BaudRate,OverSampling,ClockPrescaler;} Init;
  uint8_t *pRxBuffPtr;const uint8_t *pTxBuffPtr;uint16_t RxXferSize,RxXferCount,TxXferCount;
  uint32_t RxState,gState,ErrorCode,ReceptionType,FifoMode;
  DMA_HandleTypeDef *hdmarx,*hdmatx;
  void (*RxISR)(struct UART_Handle *),(*TxISR)(struct UART_Handle *);
} UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0x20U
#define HAL_UART_STATE_BUSY_TX 0x21U
#define HAL_UART_STATE_BUSY_RX 0x22U
#define HAL_DMA_STATE_READY 1U
#define HAL_DMA_STATE_BUSY 2U
#define HAL_DMA_STATE_ABORT 4U
#define HAL_UNLOCKED 0U
#define HAL_LOCKED 1U
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_DMA 0x10U
#define HAL_DMA_ERROR_TIMEOUT 0x20U
#define UART_PARITY_NONE 0U
#define UART_FIFOMODE_ENABLE 1U
#define HAL_UART_RECEPTION_STANDARD 0U
#define HAL_UART_RECEPTION_TOIDLE 1U
#define USE_HAL_UART_REGISTER_CALLBACKS 0
#define USART_CR1_PEIE (1U<<8)
#define USART_CR1_RXNEIE_RXFNEIE (1U<<5)
#define USART_CR1_IDLEIE (1U<<4)
#define USART_CR1_TCIE (1U<<6)
#define USART_CR1_TXEIE_TXFNFIE (1U<<7)
#define USART_CR1_RTOIE (1U<<26)
#define USART_CR2_RTOEN (1U<<23)
#define USART_CR3_EIE 1U
#define USART_CR3_DMAR (1U<<6)
#define USART_CR3_DMAT (1U<<7)
#define USART_CR3_RXFTIE (1U<<28)
#define USART_CR3_TXFTIE (1U<<23)
#define DMA_SxCR_EN 1U
#define UART_CLEAR_OREF 8U
#define UART_CLEAR_NEF 4U
#define UART_CLEAR_FEF 2U
#define UART_CLEAR_PEF 1U
#define UART_RXDATA_FLUSH_REQUEST 8U
#define UART_TXDATA_FLUSH_REQUEST 16U
#define ATOMIC_CLEAR_BIT(reg,bits) ((reg)&=~(bits))
#define ATOMIC_SET_BIT(reg,bits) ((reg)|=(bits))
#define READ_BIT(reg,bits) ((reg)&(bits))
#define HAL_IS_BIT_SET(reg,bits) (((reg)&(bits))!=0U)
#define IS_LPUART_INSTANCE(instance) 0
#define __HAL_UART_CLEAR_FLAG(u,bits) ((u)->Instance->ICR=(bits))
#define __HAL_UART_SEND_REQ(u,bits) ((u)->Instance->RQR|=(bits))
uint32_t HAL_DMA_GetState(DMA_HandleTypeDef *);
uint32_t HAL_DMA_GetError(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_DMA_Start_IT(DMA_HandleTypeDef *,uint32_t,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_DMA_Abort_IT(DMA_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *);
static void UART_DMAReceiveCplt(DMA_HandleTypeDef *d){(void)d;}
static void UART_DMARxHalfCplt(DMA_HandleTypeDef *d){(void)d;}
static void UART_DMAError(DMA_HandleTypeDef *d){(void)d;}
#endif
