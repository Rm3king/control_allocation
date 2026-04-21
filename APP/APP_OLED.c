#include "APP_OLED.h"
#include "bsp_oled.h"
#include "DUT_Data.h"
#include "DUT_LED.h"

uint8_t displaybuf[20];
void OLED_Task(uint8_t dT_ms)
{
	if(Get_OF_ON())
	{
		OLED_ShowString(3,0,"OF OK",5);
	}
	else
	{
		if(LED_STA.lowVt)
		{
			OLED_ShowString(50,0,"Power Low",9);
		}
	}
	
	
}
