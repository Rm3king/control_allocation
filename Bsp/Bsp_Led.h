#ifndef __BSP_LED_H_
#define __BSP_LED_H_

#include "hw_types.h"
#include "hw_gpio.h"
#include "sysctl.h"
//#include "hw_memmap.h"

#include "main.h"

//======
#define LED_1	0x01
#define LED_2	0x02
#define LED_3	0x04
#define LED_4	0x08

#define LED_ALL 0xFF
#define LED_ON	0
#define LED_OFF	1

//#define LED_RGB_ON	1
//#define LED_RGB_OFF	0

/*================IO配置======================*/
#define LED1_SYSCTL			SYSCTL_PERIPH_GPIOC
#define LED2_SYSCTL			SYSCTL_PERIPH_GPIOC
#define LED3_SYSCTL			SYSCTL_PERIPH_GPIOD
#define LED4_SYSCTL			SYSCTL_PERIPH_GPIOB

#define LED1_PORT			GPIOC_BASE
#define LED2_PORT			GPIOC_BASE
#define LED3_PORT			GPIOD_BASE
#define LED4_PORT			GPIOB_BASE

#define LED1_PIN			GPIO_PIN_3  //板载LED对应PC3,需要解锁

#define LED2_PIN			GPIO_PIN_7  //对应LED4
#define LED3_PIN			GPIO_PIN_3  //对应LED4
#define LED4_PIN			GPIO_PIN_2  //对应LED4

void Dvr_LedInit(void);
void Drv_LedOnOff(u8 led, u8 onoff);
void led_Toggle(u8 led);

#endif
