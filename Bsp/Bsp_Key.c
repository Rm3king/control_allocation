#include "Bsp_Key.h"



//#define KEY2_SYSCTL			SYSCTL_PERIPH_GPIOB
//#define KEY1_SYSCTL			SYSCTL_PERIPH_GPIOB
//#define KEY2_PORT			  GPIOB_BASE
//#define KEY1_PORT			  GPIOB_BASE
//#define KEY2_PIN			  GPIO_PIN_0
//#define KEY1_PIN			  GPIO_PIN_1

//#define KEY1IN          ROM_GPIOPinRead(KEY1_PORT, KEY1_PIN)
//#define KEY2IN          ROM_GPIOPinRead(KEY2_PORT, KEY2_PIN)



void Bsp_Key_Init(void)
{
	
	ROM_SysCtlPeripheralEnable(KEY1_SYSCTL); //need
	ROM_GPIODirModeSet(KEY1_PORT, KEY1_PIN, GPIO_DIR_MODE_IN);//need
	ROM_GPIOPinTypeGPIOInput(KEY1_PORT, KEY1_PIN);         //设置为输入，该句可以不用
	ROM_GPIOPadConfigSet(KEY1_PORT,KEY1_PIN,GPIO_STRENGTH_2MA,GPIO_PIN_TYPE_STD_WPU);//设置驱动能力，上拉。该句可以不用

	
	ROM_SysCtlPeripheralEnable(KEY2_SYSCTL);
	ROM_GPIODirModeSet(KEY2_PORT, KEY2_PIN, GPIO_DIR_MODE_IN);
	ROM_GPIOPinTypeGPIOInput(KEY2_PORT, KEY2_PIN);         //该句不用好像也可以
	ROM_GPIOPadConfigSet(KEY2_PORT,KEY2_PIN,GPIO_STRENGTH_2MA,GPIO_PIN_TYPE_STD_WPU);

//	ROM_SysCtlPeripheralEnable(KEY2_SYSCTL);
//	ROM_GPIODirModeSet(KEY2_PORT, KEY2_PIN, GPIO_DIR_MODE_IN);
//	ROM_GPIOPinTypeGPIOInput(KEY2_PORT, KEY2_PIN);
//	ROM_GPIOPadConfigSet(KEY2_PORT,KEY2_PIN,GPIO_STRENGTH_2MA,GPIO_PIN_TYPE_STD_WPU);	
	

}


void delay_key_ms(unsigned short int time)
{    
   unsigned short int i=0;  
   while(time--)
   {
      i=1200;  //尹工用的18000
      while(i--) ;    
   }
}  



u8 key_scan(void)
{
	if(!KEY1IN)
	{
//		delay_key_ms(1);
		if(!KEY1IN)
		return 1;
	}
	else if(!KEY2IN)
 	{
// 		delay_key_ms(1);
 		if(!KEY2IN)
 		return 2;
 	}

//	else if(!KEY6)
//	{
//		delay_key_ms(10);
//		if(!KEY6)
//		return 6;
//	}
//	else if(!KEY7)
//	{
//		delay_key_ms(10);
//		if(!KEY7)
//		return 7;
//	}	
//	else 
	return 0;		
}

