#include "Bsp_Uart.h"
#include "uart.h"

#include "Ano_OF.h"  //光流部分
#include "Drv_UP_flow.h"  //光流部分
#include "DUT_Data.h"
#include "DUT_RC.h"
//#include "DUT_RC.h"

//#include "hw_ints.h"
//#include "hw_types.h"
//#include "hw_gpio.h"
//#include "Ano_DT.h" //DD
//#include "Drv_OpenMV.h"
//#include "Drv_laser.h"

//#include "sysctl.h"
//#include "hw_memmap.h"
//TM4C的串口0对应底板串口1
//TM4C的串口2对应底板串口5
//TM4C的串口4对应底板串口2
//TM4C的串口5对应底板串口3
//TM4C的串口7对应底板串口4
//这里都以底板的串口标号为准，比如Drv_Uart1Init，为底板串口1的初始化，即TM4C的串口0
/////////////////////////////////////////////////////////////////////////////////////////////////
//#include "Drv_gps.h"

u8 U0TxDataTemp[256];
u8 U0TxInCnt = 0;
u8 U0TxOutCnt = 0;
void UART0_IRQHandler(void)
{
	uint8_t com_data;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART0_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART0_BASE,flag);		
	/*判断FIFO是否还有数据，接收FIFO中是否有可用数据。不断循环直到FIFO里没有数据为止*/		
	while(ROM_UARTCharsAvail(UART0_BASE))		
	{			
		com_data=ROM_UARTCharGet(UART0_BASE);
		ANO_DT_Data_Receive_Prepare(com_data);
//		Drv_GpsGetOneByte(com_data);
		//UARTCharPut(UART0_BASE, com_data); //DDD，UARTCharPut会一直等待发出去，这里将收到的数据发回去，用来测试串口
//    com_data = ROM_UARTCharGetNonBlocking(UART0_BASE);
//		UARTCharPutNonBlocking(UART0_BASE, com_data);
	}
	if(flag & UART_INT_TX)//如果是发送中断
	{
		Drv_Uart0TxCheck();
	}
}
/*
调用UARTCharGetNonBlocking(UART0_BASE);这函数读取FIFO里的一个数据，它跟UARTCharPutNonBlocking函数是一对，一个接收，一个发送。
固件库中用于UART接收发送的函数还有一对是
int32_t UARTCharGet(uint32_t ui32Base);
void UARTCharPut(uint32_t ui32Base, unsigned char ucData);
这两个函数差了一个NonBlocking，区别就是如果没有NonBlocking函数会等待FIFO中有数据再接收，等待FIFO中有空位再发送。
而带上了NonBlocking的如果遇到接收时FIFO为空，发送时FIFO已满时直接返回false而不在那循环等待。
*/
void Drv_Uart0Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);//使能外设串口0
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);//使能外设串口0所用的端口GPIOA
	
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART0_RX);//设置串口0的接收端口 GPIO_PA0_U0RX
	ROM_GPIOPinConfigure(UART0_TX);//设置串口0的发送端口 GPIO_PA1_U0TX
	ROM_GPIOPinTypeUART(UART0_PORT, UART0_PIN_TX | UART0_PIN_RX);//设置串口0的 GPIOA_BASE，GPIO_PIN_1，GPIO_PIN_0 
	/*配置串口号，时钟源和波特率，数据格式8位，1个停止位，没有校验位*/		
	ROM_UARTConfigSetExpClk(UART0_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置，//FIFO填入7/8满（也就是14byte）时触发接收中断*/
	ROM_UARTFIFOLevelSet(UART0_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART0_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART0_BASE );
	/*使能UART0接收中断，注册UART0_IRQHandler中断函数*/			
	UARTIntRegister(UART0_BASE,UART0_IRQHandler);			
	ROM_IntPrioritySet(INT_UART0, USER_INT2);//设置中断优先级
	ROM_UARTTxIntModeSet(UART0_BASE,UART_TXINT_MODE_EOT);//设置UART发送中模式，为发送空闲时触发中断
//	ROM_UARTIntEnable(UART0_BASE,UART_INT_RX | UART_INT_TX);//使能中断源，接收中断、接收超时中断、发送中断
		ROM_UARTIntEnable(UART0_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);//使能中断源，接收中断、接收超时中断(此时收到一个字节也会中断)、发送中断
}
void Drv_Uart0SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U0TxDataTemp[U0TxInCnt++] = * ( data + i );////UARTCharPut(UART0_BASE, ’c’));
	}
	Drv_Uart0TxCheck();
}
void Drv_Uart0TxCheck(void)
{
	while( (U0TxOutCnt != U0TxInCnt) && (ROM_UARTCharPutNonBlocking(UART0_BASE,U0TxDataTemp[U0TxOutCnt])) )
		//将一个字符发送到指定端口的发送FIFO。此函数不会阻塞
		U0TxOutCnt++;
}

/////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////
u8 U1TxDataTemp[256];
u8 U1TxInCnt = 0;
u8 U1TxOutCnt = 0;
void UART1_IRQHandler(void)
{
	uint8_t com_data1;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART1_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART1_BASE,flag);		
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART1_BASE))		
	{			
		com_data1=ROM_UARTCharGet(UART1_BASE);
//		ANO_DT_Data_Receive_Prepare(com_data);
		//UARTCharPut(UART1_BASE, com_data1); //DDD，将收到的数据发回去，用来测试串口
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart1TxCheck();
	}
}
void Drv_Uart1Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
	
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART1_RX);
	ROM_GPIOPinConfigure(UART1_TX);
	ROM_GPIOPinTypeUART(UART1_PORT, UART1_PIN_TX | UART1_PIN_RX);
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART1_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART1_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART1_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART1_BASE );
	/*使能UART0接收中断*/			
	UARTIntRegister(UART1_BASE,UART1_IRQHandler);			
	ROM_IntPrioritySet(INT_UART1, USER_INT2);
	ROM_UARTTxIntModeSet(UART1_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART1_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart1SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U1TxDataTemp[U1TxInCnt++] = * ( data + i );
	}
	Drv_Uart1TxCheck();
}
void Drv_Uart1TxCheck(void)
{
	while( (U1TxOutCnt != U1TxInCnt) && (ROM_UARTCharPutNonBlocking(UART1_BASE,U1TxDataTemp[U1TxOutCnt])) )
		U1TxOutCnt++;
}

/////////////////////////////////////////////////////////////////////////////////////////////////
u8 U2TxDataTemp[256];
u8 U2TxInCnt = 0;
u8 U2TxOutCnt = 0;
void UART2_IRQHandler(void)
{
	uint8_t com_data2;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART2_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART2_BASE,flag);	
//	UARTprintf("enter1\r");
//	UARTprintf("enter u2\r\n");	
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART2_BASE))		
	{			
		com_data2=ROM_UARTCharGet(UART2_BASE);
		//匿名光流解析
		if(Get_OF_type()==1)
		{
			AnoOF_GetOneByte(com_data2);
		}
		//优像光流解析
		if(Get_OF_type()==2)
		{
			OFGetByte(com_data2);
		}	
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart2TxCheck();
	}
}
void Drv_Uart2Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART2);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOG);

//	/*PD7解锁操作*/
//	HWREG(UART2_PORT + GPIO_O_LOCK) = GPIO_LOCK_KEY; 
//	HWREG(UART2_PORT + GPIO_O_CR) = UART2_PIN_TX;
//	HWREG(UART2_PORT + GPIO_O_LOCK) = 0x00;
	
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART2_RX);
	ROM_GPIOPinConfigure(UART2_TX);
	ROM_GPIOPinTypeUART(UART2_PORT, UART2_PIN_TX | UART2_PIN_RX);
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART2_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART2_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART2_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART2_BASE );
	/*使能UART0接收中断*/			
	UARTIntRegister(UART2_BASE,UART2_IRQHandler);			
	ROM_IntPrioritySet(INT_UART2, USER_INT2);
	ROM_UARTTxIntModeSet(UART2_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART2_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart2SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U2TxDataTemp[U2TxInCnt++] = * ( data + i );
	}
	Drv_Uart2TxCheck();
}
void Drv_Uart2TxCheck(void)
{
	while( (U2TxOutCnt != U2TxInCnt) && (ROM_UARTCharPutNonBlocking(UART2_BASE,U2TxDataTemp[U2TxOutCnt])) )
		U2TxOutCnt++;
}
///////////////////////////////////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////////////////////////
u8 U3TxDataTemp[256];
u8 U3TxInCnt = 0;
u8 U3TxOutCnt = 0;
void UART3_IRQHandler(void)
{
	uint8_t com_data3;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART3_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART3_BASE,flag);		
//	UARTprintf("enter2\r");
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART3_BASE))		
	{			
		com_data3=ROM_UARTCharGet(UART3_BASE);
		//UARTCharPut(UART3_BASE, com_data3); //DDD，将收到的数据发回去，用来测试串口
		//ANO_DT_Data_Receive_Prepare(com_data);
//		OpenMV2_Byte_Get(com_data);
		
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart3TxCheck();
	}
}
void Drv_Uart3Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART3);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC);
	

	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART3_RX);
	ROM_GPIOPinConfigure(UART3_TX);
	ROM_GPIOPinTypeUART(UART3_PORT, UART3_PIN_TX | UART3_PIN_RX);
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART3_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART3_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART3_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART3_BASE );
	/*使能UART3接收中断*/			
	UARTIntRegister(UART3_BASE,UART3_IRQHandler);			
	ROM_IntPrioritySet(INT_UART3, USER_INT3);
	ROM_UARTTxIntModeSet(UART3_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART3_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart3SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U3TxDataTemp[U3TxInCnt++] = * ( data + i );
	}
	Drv_Uart3TxCheck();
}
void Drv_Uart3TxCheck(void)
{
	while( (U3TxOutCnt != U3TxInCnt) && (ROM_UARTCharPutNonBlocking(UART3_BASE,U3TxDataTemp[U3TxOutCnt])) )
		U3TxOutCnt++;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
u8 U4TxDataTemp[256];
u8 U4TxInCnt = 0;
u8 U4TxOutCnt = 0;
void UART4_IRQHandler(void)
{
	uint8_t com_data4;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART4_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART4_BASE,flag);		
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART4_BASE))		
	{			
		com_data4=ROM_UARTCharGet(UART4_BASE);
		//UARTCharPut(UART4_BASE, com_data4); //DDD，将收到的数据发回去，用来测试串口
//
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart4TxCheck();
	}
}
void Drv_Uart4Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART4);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC);
	
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART4_RX);
	ROM_GPIOPinConfigure(UART4_TX);
	ROM_GPIOPinTypeUART(UART4_PORT, UART4_PIN_TX | UART4_PIN_RX);
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART4_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART4_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART4_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART4_BASE );
	/*使能UART0接收中断*/			
	UARTIntRegister(UART4_BASE,UART4_IRQHandler);			
	ROM_IntPrioritySet(INT_UART4, USER_INT2);
	ROM_UARTTxIntModeSet(UART4_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART4_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart4SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U4TxDataTemp[U4TxInCnt++] = * ( data + i );
	}
	Drv_Uart4TxCheck();
}
void Drv_Uart4TxCheck(void)
{
	while( (U4TxOutCnt != U4TxInCnt) && (ROM_UARTCharPutNonBlocking(UART4_BASE,U4TxDataTemp[U4TxOutCnt])) )
		U4TxOutCnt++;
}

/////////////////////////////////////////////////////////////////////////////////////////////////
u8 U5TxDataTemp[256];
u8 U5TxInCnt = 0;
u8 U5TxOutCnt = 0;
void UART5_IRQHandler(void)
{
	uint8_t com_data5;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART5_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART5_BASE,flag);		
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART5_BASE))		
	{			
		com_data5=ROM_UARTCharGet(UART5_BASE);
		//UARTCharPut(UART5_BASE, com_data5); //DDD，将收到的数据发回去，用来测试串口
		//ANO_DT_Data_Receive_Prepare(com_data);
//		Drv_Laser_GetOneByte(com_data);
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart5TxCheck();
	}
}
void Drv_Uart5Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART5);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOJ);	//PJ2
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART5_RX);
	ROM_GPIOPinConfigure(UART5_TX);
	ROM_GPIOPinTypeUART(UART5TX_PORT, UART5_PIN_TX);
	ROM_GPIOPinTypeUART(UART5RX_PORT, UART5_PIN_RX);
	
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART5_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART5_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART5_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART5_BASE );
	/*使能UART0接收中断*/			
	UARTIntRegister(UART5_BASE,UART5_IRQHandler);			
	ROM_IntPrioritySet(INT_UART5, USER_INT2);
	ROM_UARTTxIntModeSet(UART5_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART5_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart5SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U5TxDataTemp[U5TxInCnt++] = * ( data + i );
	}
	Drv_Uart5TxCheck();
}
void Drv_Uart5TxCheck(void)
{
	while( (U5TxOutCnt != U5TxInCnt) && (ROM_UARTCharPutNonBlocking(UART5_BASE,U5TxDataTemp[U5TxOutCnt])) )
		U5TxOutCnt++;
}


///////串口6和USB重复////////////////////

u8 U6TxDataTemp[256];
u8 U6TxInCnt = 0;
u8 U6TxOutCnt = 0;
extern u8 of_init_type;
void UART6_IRQHandler(void)
{
	uint8_t com_data6;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART6_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART6_BASE,flag);		
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART6_BASE))		
	{			
		com_data6=ROM_UARTCharGet(UART6_BASE);
//		ANO_DT_Data_Receive_Prepare(com_data6); //用来接收上位机发的数据
		//UARTCharPut(UART6_BASE, com_data6); //DDD，将收到的数据发回去，用来测试串口
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart6TxCheck();
	}
}
void Drv_Uart6Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART6);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
	
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART6_RX);
	ROM_GPIOPinConfigure(UART6_TX);
	ROM_GPIOPinTypeUART(UART6_PORT, UART6_PIN_TX | UART6_PIN_RX);
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART6_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART6_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART6_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART6_BASE );
	/*使能UART0接收中断*/			
	UARTIntRegister(UART6_BASE,UART6_IRQHandler);			
	ROM_IntPrioritySet(INT_UART6, USER_INT2);
	ROM_UARTTxIntModeSet(UART6_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART6_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart6SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U6TxDataTemp[U6TxInCnt++] = * ( data + i );
	}
	Drv_Uart6TxCheck();
}
void Drv_Uart6TxCheck(void)
{
	while( (U6TxOutCnt != U6TxInCnt) && (ROM_UARTCharPutNonBlocking(UART6_BASE,U6TxDataTemp[U6TxOutCnt])) )
		U6TxOutCnt++;
}

///////////////////////////////////////////////////////////////////////////////////////////////////
//#include "Ano_OF.h"
//#include "Drv_UP_Flow.h"
u8 U7TxDataTemp[256];
u8 U7TxInCnt = 0;
u8 U7TxOutCnt = 0;
extern u8 of_init_type;

void UART7_IRQHandler(void)
{
	uint8_t com_data7;
	/*获取中断标志 原始中断状态 不屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(UART7_BASE,1);
	/*清除中断标志*/	
	ROM_UARTIntClear(UART7_BASE,flag);		
	/*判断FIFO是否还有数据*/		
	while(ROM_UARTCharsAvail(UART7_BASE))		
	{			
		com_data7=ROM_UARTCharGet(UART7_BASE);
		//UARTCharPut(UART7_BASE, com_data7); //DDD，将收到的数据发回去，用来测试串口
//		//匿名光流解析
//		if(of_init_type!=2)
//		{
//			AnoOF_GetOneByte(com_data7);
////			UARTprintf("aof dat\r\n");
//		}
//		//优像光流解析
//		if(of_init_type!=1)
//		{
//			OFGetByte(com_data7);
//		}
	}
	if(flag & UART_INT_TX)
	{
		Drv_Uart7TxCheck();
	}
}
void Drv_Uart7Init(uint32_t baudrate)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART7);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
	
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART7_RX);
	ROM_GPIOPinConfigure(UART7_TX);
	ROM_GPIOPinTypeUART(UART7_PORT, UART7_PIN_TX | UART7_PIN_RX);
	/*配置串口号波特率和时钟源*/		
	ROM_UARTConfigSetExpClk(UART7_BASE, ROM_SysCtlClockGet(), baudrate,(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
	/*FIFO设置*/
	ROM_UARTFIFOLevelSet(UART7_BASE,UART_FIFO_TX7_8,UART_FIFO_RX7_8);
	ROM_UARTFIFOEnable(UART7_BASE);
	/*使能串口*/
	ROM_UARTEnable( UART7_BASE );
	/*使能UART0接收中断*/			
	UARTIntRegister(UART7_BASE,UART7_IRQHandler);			
	ROM_IntPrioritySet(INT_UART7, USER_INT2);
	ROM_UARTTxIntModeSet(UART7_BASE,UART_TXINT_MODE_EOT);
	ROM_UARTIntEnable(UART7_BASE,UART_INT_RX | UART_INT_RT | UART_INT_TX);
}
void Drv_Uart7SendBuf(u8 *data, u8 len)
{
	for(u8 i=0; i<len; i++)
	{
		U7TxDataTemp[U7TxInCnt++] = * ( data + i );
	}
	Drv_Uart7TxCheck();
}
void Drv_Uart7TxCheck(void)
{
	while( (U7TxOutCnt != U7TxInCnt) && (ROM_UARTCharPutNonBlocking(UART7_BASE,U7TxDataTemp[U7TxOutCnt])) )
		U7TxOutCnt++;
}



u16 Rc_Sbus_Data[16]; //SBUS接受的数据
u8 sbus_flag;
/*
sbus flags的结构如下所示：
flags：
bit7 = ch17 = digital channel (0x80)
bit6 = ch18 = digital channel (0x40)
bit5 = Frame lost, equivalent red LED on receiver (0x20)
bit4 = failsafe activated (0x10) b: 0001 0000
bit3 = n/a
bit2 = n/a
bit1 = n/a
bit0 = n/a
*/

/*
后续还得处理，进行摇杆量变化	
CH_N[i] = 0.65f *((s16)Rc_Sbus_In[i] - 1024); //248 --1024 --1800,处理成大约+-500摇杆量
*/

static void Sbus_Decode(uint8_t data)
{
	static uint8_t i;
  static uint8_t DataCnt  = 0;
	static uint8_t SUBS_RawData[25];
	/*接收数据*/
	 SUBS_RawData[DataCnt++]=data;  
    /*每帧数据长度为25*/
    if(DataCnt >= 25)
    {
//			DataCnt = 0; //DDDD
        /*判断帧头帧尾是否正确 只要有一个不正确就退出函数*/
        if(SUBS_RawData[0] == 0x0F && SUBS_RawData[24] == 0)
		{
			DataCnt = 0;
			Rc_Sbus_Data[0] = (s16)(SUBS_RawData[2] & 0x07) << 8 | SUBS_RawData[1];
			Rc_Sbus_Data[1] = (s16)(SUBS_RawData[3] & 0x3f) << 5 | (SUBS_RawData[2] >> 3);
			Rc_Sbus_Data[2] = (s16)(SUBS_RawData[5] & 0x01) << 10 | ((s16)SUBS_RawData[4] << 2) | (SUBS_RawData[3] >> 6);
			Rc_Sbus_Data[3] = (s16)(SUBS_RawData[6] & 0x0F) << 7 | (SUBS_RawData[5] >> 1);
			Rc_Sbus_Data[4] = (s16)(SUBS_RawData[7] & 0x7F) << 4 | (SUBS_RawData[6] >> 4);
			Rc_Sbus_Data[5] = (s16)(SUBS_RawData[9] & 0x03) << 9 | ((s16)SUBS_RawData[8] << 1) | (SUBS_RawData[7] >> 7);
			Rc_Sbus_Data[6] = (s16)(SUBS_RawData[10] & 0x1F) << 6 | (SUBS_RawData[9] >> 2);
			Rc_Sbus_Data[7] = (s16)SUBS_RawData[11] << 3 | (SUBS_RawData[10] >> 5);
			
			Rc_Sbus_Data[8] = (s16)(SUBS_RawData[13] & 0x07) << 8 | SUBS_RawData[12];
			Rc_Sbus_Data[9] = (s16)(SUBS_RawData[14] & 0x3f) << 5 | (SUBS_RawData[13] >> 3);
			Rc_Sbus_Data[10] = (s16)(SUBS_RawData[16] & 0x01) << 10 | ((s16)SUBS_RawData[15] << 2) | (SUBS_RawData[14] >> 6);
			Rc_Sbus_Data[11] = (s16)(SUBS_RawData[17] & 0x0F) << 7 | (SUBS_RawData[16] >> 1);
			Rc_Sbus_Data[12] = (s16)(SUBS_RawData[18] & 0x7F) << 4 | (SUBS_RawData[17] >> 4);
			Rc_Sbus_Data[13] = (s16)(SUBS_RawData[20] & 0x03) << 9 | ((s16)SUBS_RawData[19] << 1) | (SUBS_RawData[18] >> 7);
			Rc_Sbus_Data[14] = (s16)(SUBS_RawData[21] & 0x1F) << 6 | (SUBS_RawData[20] >> 2);
			Rc_Sbus_Data[15] = (s16)SUBS_RawData[22] << 3 | (SUBS_RawData[21] >> 5);
				//标志位,低四位保留，位7：6表示两个开关通道（通道17和18）
				//位5表示帧丢失，接收机红色LED亮起，我的理解是，如果这一位为1，表示这一帧信号出问题了，接收机红色LED亮起。
				//位4表示故障保护激活，意思应该是说如果这一位为1，激活接受方故障保护（失控标记）			
			sbus_flag = SUBS_RawData[23];
			/*一帧数据解析完成*/
			
			//user
			//
			if(sbus_flag & 0x10)
			{
				//如果有数据且能接收到有失控标记，则不处理，转嫁成无数据失控。
			}
			else
			{
				//否则有数据就喂狗
				for(u8 i = 0;i < 8;i++)//原RC接收程序只设计了8个通道
				{
  				RC_CH_watch_dog_Clear(i);  //通道看门狗，做了限制通道数最大8与cwd_cnt[ch_n]清零
				}
			}			
		}
		/*帧头或帧尾出错,数据整体前移1位，下一位数据将加入在数组最后再次凑足一帧（25byte）*/
		else
		{
			for( i=0; i<24;i++)
				SUBS_RawData[i] = SUBS_RawData[i+1];
			DataCnt = 24;
		}
	}
}

/*获取Bsp层RC数据给上层使用*/
uint16_t* Bsp_RC_Get(void)
{
	return Rc_Sbus_Data;
}


/*
UART3的FIFO深度配置为2，接收数据时稍微缓冲了一下，然后进入中断服务函数Sbus_IRQHandler
在中断函数中，取出收到的每一个字节，调用Sbus_Decode进行解码。在Sbus_Decode中，先把数据填入SUBS_RawData数组，凑足一帧长度后才能尝试解码。
解码时，先判断帧头帧尾，如果不匹配，就把数据整体前移，在末尾添加新数据，直到匹配为止。
匹配后就按照SBUS协议进行数据拼接，把数据暂存在Rc_Sbus_In中等待进一步处理，并且给通道看门狗喂狗ch_watch_dog_feed(Chan)
*/

static void UART7_Sbus_IRQHandler(void)
{
	uint8_t com_data;	
	/*获取中断标志 原始中断状态 屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(SBUS_UART,1);
	/*清除中断标志*/
	ROM_UARTIntClear(SBUS_UART,flag);
	ROM_UARTRxErrorClear( SBUS_UART );//清除所有报告的接收器错误
	/*判断FIFO是否还有数据*/
	while(ROM_UARTCharsAvail(SBUS_UART))			
	{
		com_data=UART7->DR;
		Sbus_Decode(com_data);	//解码接收到的数据
	}
}
/*
简单说，SBUS信号就是一种特殊的UART信号，相比于普通UART信号，SBUS信号经过硬件取反后可以直接用UART控制器处理，注意必须要进行硬件取反，软件取反不行
接受串口配置：波特率100k，8位数据位，偶校验，2位停止位，无控流（硬件流控制），25个字节、
SBUS规定了一个数据传输协议，格式为 [startbyte] [data1][data2]…[data22][flags][endbyte]（帧头、帧尾、标志+22个数据字节，一帧共25字节）
22个数据字节对应16个通道（ch1-ch16），每个通道11bit（22x8=16x11=176），数据范围在0-2047之间，基本上是1102~1927，中值为1500；
更详细的介绍，参见：SBUS协议：SBUS解析与合成


配置PC6复用UART3功能，UART频率为系统频率80M，波特率100k，8位数据位，2位停止位，偶校验，FIFO深度1/8（16*1/8=2）
打开了串口接收中断 & 溢出错误中断
关于UART的详细介绍，参见TM4C123G学习记录(6)–UART
*/

void RC_SBUS_Init(void)
{
	ROM_SysCtlPeripheralEnable(SBUS_SYSCTL);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART7);
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART7_RX);
	ROM_GPIOPinTypeUART( UART7_PORT ,UART7_PIN_RX );//只用到接收管脚
	/*配置串口的波特率和时钟源*/
	ROM_UARTConfigSetExpClk( SBUS_UART ,SysCtlClockGet(), SBUS_BAUDRATE ,UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_TWO | UART_CONFIG_PAR_EVEN );//8位数据位，2位停止位，偶校验
	/*FIFO设置*/	
	ROM_UARTFIFOLevelSet( SBUS_UART , UART_FIFO_TX1_8 , UART_FIFO_RX1_8 );//设置产生中断的FIFO级别,这里设置少字节，表示进中断快
	ROM_UARTFIFOEnable(SBUS_UART);
	/*使能串口*/
	ROM_UARTEnable( SBUS_UART );
	/*串口中断配置与使能*/		
	UARTIntRegister( SBUS_UART , UART7_Sbus_IRQHandler );  //Sbus_IRQHandler 中断服务函数
	ROM_IntPrioritySet( INT_UART7 , USER_INT6 );//中断优先级
	ROM_UARTIntEnable( SBUS_UART , UART_INT_RX | UART_INT_OE );
}

