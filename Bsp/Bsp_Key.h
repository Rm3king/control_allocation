#ifndef __BSP_Key_H_
#define __BSP_Key_H_

#include "hw_types.h"
#include "hw_gpio.h"
#include "sysctl.h"
//#include "hw_memmap.h"

#include "main.h"

//°´¼ü²¿·Ö
#define KEY2_SYSCTL			SYSCTL_PERIPH_GPIOK
#define KEY2_PORT			  GPIOK_BASE
#define KEY2_PIN			  GPIO_PIN_0
#define KEY2IN          ROM_GPIOPinRead(KEY2_PORT, KEY2_PIN)


#define KEY1_SYSCTL			SYSCTL_PERIPH_GPIOK
#define KEY1_PORT			  GPIOK_BASE
#define KEY1_PIN			  GPIO_PIN_1
#define KEY1IN          ROM_GPIOPinRead(KEY1_PORT, KEY1_PIN)


#define KEY1    1
#define KEY2    2

void Bsp_Key_Init(void);
u8 key_scan(void);

#endif
