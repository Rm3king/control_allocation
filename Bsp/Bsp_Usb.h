#ifndef __BSP_USB_H__
#define __BSP_USB_H__
//==ÒýÓÃ

#include "main.h"



#include "usb.h"
#include "hw_ints.h"
#include "usblib.h"
#include "usbcdc.h"
#include "usb-ids.h"
#include "usbdevice.h"
#include "usbdcdc.h"

#include "usb_serial_structs.h"

void Tm4c_UsbCdcInit(void);
void Tm4c_UsbCdcSend( const uint8_t* data , uint16_t length );
uint16_t Tm4c_UsbCdcRead( uint8_t* data , uint16_t length );

#endif
