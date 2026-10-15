#include "usb_transport.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usbd_cdc_interface.h"
#include "usbd_desc.h"
#include <stdio.h>
void usb_transport_init(void){(void)USBD_Init(&USBD_Device,&VCP_Desc,0U);(void)USBD_RegisterClass(&USBD_Device,&USBD_CDC);(void)USBD_CDC_RegisterInterface(&USBD_Device,&USBD_CDC_fops);(void)USBD_Start(&USBD_Device);}
void usb_transport_send_frame(const fusion_frame_t *f){static char line[192];int n=snprintf(line,sizeof(line),"FUSION,%lu,%u,%u,%u,%u,0x%08lx\r\n",(unsigned long)f->timestamp_ms,(unsigned)f->imu.state,(unsigned)f->gnss_a.state,(unsigned)f->gnss_b.state,(unsigned)f->wheels.state,(unsigned long)f->fault_bits);if(n>0&&(size_t)n<sizeof(line))(void)usb_cdc_transmit((const uint8_t*)line,(uint16_t)n);}
