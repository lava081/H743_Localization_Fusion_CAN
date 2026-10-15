#ifndef USB_TRANSPORT_H
#define USB_TRANSPORT_H
#include "fusion_types.h"
void usb_transport_init(void); void usb_transport_send_frame(const fusion_frame_t *frame);
#endif
