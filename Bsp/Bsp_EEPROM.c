#include "Bsp_EEPROM.h"
#include "Bsp_Uart.h"
#include "DUT_Data.h"

void Bsp_ParamterInit(void)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_EEPROM0);   //使用TM4C内部2K的eeprom
	ROM_EEPROMInit();//执行任何必要的恢复，以防在写期间电源故障
}


void Bsp_ParamterRead(void)  //DDD
{
	ROM_EEPROMRead((uint32_t *)Para.byte,0X00,2048);
}

void Bsp_ParamterSave(void)   //DDD
{
	ROM_EEPROMProgram((uint32_t *)Para.byte,0X00,2048);
}
