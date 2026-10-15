#include "usbd_cdc_interface.h"
#include "usbd_cdc.h"
USBD_HandleTypeDef USBD_Device;
static uint8_t rx_buffer[APP_RX_DATA_SIZE];
static int8_t cdc_init(void){USBD_CDC_SetRxBuffer(&USBD_Device,rx_buffer);return USBD_OK;}
static int8_t cdc_deinit(void){return USBD_OK;}
static int8_t cdc_control(uint8_t cmd,uint8_t *pbuf,uint16_t length){(void)cmd;(void)pbuf;(void)length;return USBD_OK;}
static int8_t cdc_receive(uint8_t *buf,uint32_t *len){(void)buf;(void)len;USBD_CDC_SetRxBuffer(&USBD_Device,rx_buffer);USBD_CDC_ReceivePacket(&USBD_Device);return USBD_OK;}
static int8_t cdc_tx_complete(uint8_t *buf,uint32_t *len,uint8_t epnum){(void)buf;(void)len;(void)epnum;return USBD_OK;}
USBD_CDC_ItfTypeDef USBD_CDC_fops={cdc_init,cdc_deinit,cdc_control,cdc_receive,cdc_tx_complete};
uint8_t usb_cdc_transmit(const uint8_t *data,uint16_t length){USBD_CDC_HandleTypeDef *h=(USBD_CDC_HandleTypeDef*)USBD_Device.pClassData;if(h==NULL||h->TxState!=0U)return USBD_BUSY;USBD_CDC_SetTxBuffer(&USBD_Device,(uint8_t*)data,length);return USBD_CDC_TransmitPacket(&USBD_Device);}
