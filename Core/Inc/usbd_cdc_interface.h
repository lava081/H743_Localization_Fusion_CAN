#ifndef USBD_CDC_INTERFACE_H
#define USBD_CDC_INTERFACE_H
#include "usbd_cdc.h"
#define APP_RX_DATA_SIZE 256U
extern USBD_HandleTypeDef USBD_Device;
extern USBD_CDC_ItfTypeDef USBD_CDC_fops;
uint8_t usb_cdc_transmit(const uint8_t *data,uint16_t length);
#endif
