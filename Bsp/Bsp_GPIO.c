/******************************************************************************
* 文件名：	MCU_gpio.c
* 功  能：	GPIO驱动
* 备  注：	无
*******************************************************************************/

#include "Bsp_GPIO.h"
#include "APP_Scheduler.h"
#include "Drv_Icm20602.h"
#include "Drv_ak8975.h"
#include "Drv_spl06.h"

/******************************************************************************
* 函  数：void Drv_Icm20602CSPinInit(void)
* 功  能：icm20602的CS初始化
* 参  数：无
* 返回值：无
* 备  注：无
*******************************************************************************/
void Drv_Icm20602CSPinInit(void)
{
	ROM_SysCtlPeripheralEnable(ICM_CSPIN_SYSCTL);
	ROM_GPIOPinTypeGPIOOutput(ICM20602_CS_PORT, ICM20602_CS_PIN);
	ROM_GPIOPadConfigSet(ICM20602_CS_PORT,ICM20602_CS_PIN,GPIO_STRENGTH_12MA,GPIO_PIN_TYPE_STD);	
	ROM_GPIOPinWrite(ICM20602_CS_PORT, ICM20602_CS_PIN, ICM20602_CS_PIN);
}
/******************************************************************************
* 函  数：void Drv_AK8975CSPinInit(void)
* 功  能：ak8975的CS初始化
* 参  数：无
* 返回值：无
* 备  注：无
*******************************************************************************/
void Drv_AK8975CSPinInit(void)
{
	ROM_SysCtlPeripheralEnable(AK_CSPIN_SYSCTL);
	ROM_GPIOPinTypeGPIOOutput(AK8975_CS_PORT, AK8975_CS_PIN);
	ROM_GPIOPinWrite(AK8975_CS_PORT, AK8975_CS_PIN, AK8975_CS_PIN);
}
/******************************************************************************
* 函  数：void Drv_SPL06CSPinInit(void)
* 功  能：spl06的CS初始化
* 参  数：无
* 返回值：无
* 备  注：无
*******************************************************************************/
void Drv_SPL06CSPinInit(void)
{
  ROM_SysCtlPeripheralEnable(SPL_CSPIN_SYSCTL);
	ROM_GPIOPinTypeGPIOOutput(SPL06_CS_PORT, SPL06_CS_PIN);
	ROM_GPIOPinWrite(SPL06_CS_PORT, SPL06_CS_PIN, SPL06_CS_PIN);
}
/******************************************************************************
* 函  数：void Drv_Icm20602IrqHandler(void)
* 功  能：外部中断回调
* 参  数：无
* 返回值：无
* 备  注：1ms中断已由TM4C定时器执行
*******************************************************************************/
void Drv_Icm20602IrqHandler(void)
{
	//清除中断标记
	GPIOIntClear(ICM20602_READY_PORT, ICM20602_READY_PIN);
}
/******************************************************************************
* 函  数：void Drv_Icm20602ReadyPinInit(void)
* 功  能：输入引脚初始化
* 参  数：无
* 返回值：无
* 备  注：连接icm20602触发中断
*******************************************************************************/
void Drv_Icm20602ReadyPinInit(void)
{
	ROM_SysCtlPeripheralEnable(ICM_READYPIN_SYSCTL);
	ROM_GPIODirModeSet(ICM20602_READY_PORT, ICM20602_READY_PIN, GPIO_DIR_MODE_IN);
	ROM_GPIOPinTypeGPIOInput(ICM20602_READY_PORT, ICM20602_READY_PIN);
	ROM_GPIOPadConfigSet(ICM20602_READY_PORT,ICM20602_READY_PIN,GPIO_STRENGTH_8MA,GPIO_PIN_TYPE_STD_WPD);
	ROM_GPIOIntTypeSet(ICM20602_READY_PORT, ICM20602_READY_PIN , GPIO_RISING_EDGE);
	//GPIO注册中断
	GPIOIntRegister(ICM20602_READY_PORT, Drv_Icm20602IrqHandler);
	//使能中断
	GPIOIntEnable(ICM20602_READY_PORT, ICM20602_READY_PIN);
	//设置中断优先级
	ROM_IntPrioritySet(ICM20602_READY_INT_PORT, USER_INT7);
}

