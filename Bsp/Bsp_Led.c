#include "Bsp_Led.h"


/*
设置核心板上蓝色LED管脚为输出,默认输出低
设置底板三个LED作为输出,默认输出低
设置PD7与PF0作为输出(解锁)
*/
void Dvr_LedInit(void)
{
	ROM_SysCtlPeripheralEnable(LED1_SYSCTL);//need
//	ROM_SysCtlPeripheralEnable(LED2_SYSCTL);
//  ROM_SysCtlPeripheralEnable(LED3_SYSCTL);
//  ROM_SysCtlPeripheralEnable(LED4_SYSCTL);
	
//	HWREG(GPIOC_BASE+GPIO_O_LOCK) = GPIO_LOCK_KEY;//解锁PC2
//	HWREG(GPIOC_BASE+GPIO_O_CR)   |= GPIO_PIN_2;
//	HWREG(GPIOC_BASE+GPIO_O_LOCK) = 0x0;
	
//	/* Unlock PD7 */
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD); //解锁PD7,必须先给时钟，否则卡死
	HWREG(GPIOD_BASE + GPIO_O_LOCK) = GPIO_LOCK_KEY;
	HWREG(GPIOD_BASE + GPIO_O_CR)  |= GPIO_PIN_7;
	HWREG(GPIOD_BASE + GPIO_O_LOCK) = 0x00;

	/* Unlock PF0 */
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF); //解锁PF0,必须先给时钟，否则卡死
	HWREG(GPIOF_BASE + GPIO_O_LOCK) = GPIO_LOCK_KEY;
	HWREG(GPIOF_BASE + GPIO_O_CR) |= GPIO_PIN_0;
	HWREG(GPIOF_BASE + GPIO_O_LOCK) = 0x00;	
	

	HWREG(GPIOC_BASE+GPIO_O_LOCK) = GPIO_LOCK_KEY;   //解锁PC3
	HWREG(GPIOC_BASE+GPIO_O_CR)   |= GPIO_PIN_3;
	HWREG(GPIOC_BASE+GPIO_O_LOCK) = 0x0;
	
	ROM_GPIOPinTypeGPIOOutput(LED1_PORT, LED1_PIN);//need
//	ROM_GPIOPinTypeGPIOOutput(LED2_PORT, LED2_PIN);
//	ROM_GPIOPinTypeGPIOOutput(LED3_PORT, LED3_PIN);
//	ROM_GPIOPinTypeGPIOOutput(LED4_PORT, LED4_PIN);
	
//	ROM_GPIOPinWrite(LED1_PORT, LED1_PIN, 0);
//	ROM_GPIOPinWrite(LED2_PORT, LED2_PIN, 0);
//	ROM_GPIOPinWrite(LED3_PORT, LED3_PIN, 0);
//	ROM_GPIOPinWrite(LEDS_PORT, LEDS_PIN, 0);
	
////	//初始化点亮蓝色
	Drv_LedOnOff(LED_1, LED_OFF);
//	Drv_LedOnOff(LED_2, LED_OFF);
//	Drv_LedOnOff(LED_3, LED_OFF);
//	Drv_LedOnOff(LED_4, LED_OFF);
	
}

void Drv_LedOnOff(u8 led, u8 onoff)
{
	if(led & LED_1)
	{
		if(onoff)
			ROM_GPIOPinWrite(LED2_PORT, LED1_PIN, LED1_PIN);//设置管脚为高电平输出
		else
			ROM_GPIOPinWrite(LED2_PORT, LED1_PIN, 0);       //设置管脚为低电平输出
	}
//	if(led & LED_2)
//	{
//		if(onoff)
//			ROM_GPIOPinWrite(LED1_PORT, LED2_PIN, LED2_PIN);
//		else
//			ROM_GPIOPinWrite(LED1_PORT, LED2_PIN, 0);
//	}
//	if(led & LED_3)
//	{
//		if(onoff)
//			ROM_GPIOPinWrite(LED3_PORT, LED3_PIN, LED3_PIN);
//		else
//			ROM_GPIOPinWrite(LED3_PORT, LED3_PIN, 0);
//	}
//	if(led & LED_4)
//	{
//		if(onoff)
//			ROM_GPIOPinWrite(LED4_PORT, LED4_PIN, LED4_PIN);
//		else
//			ROM_GPIOPinWrite(LED4_PORT, LED4_PIN, 0);
//	}
}

static u8 led_Toggle_flag;
void led_Toggle(u8 led)
{
	
	if(led_Toggle_flag == 0)
	{
	  Drv_LedOnOff(led,1);
		led_Toggle_flag = 2;
	}
	else
	{
	  Drv_LedOnOff(led,0);
		led_Toggle_flag = 0;
	}
}

