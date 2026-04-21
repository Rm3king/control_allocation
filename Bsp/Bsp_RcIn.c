#include "Bsp_RcIn.h"
#include "Timer.h"
#include "hw_ints.h"
#include "uart.h"
//
#include "Ano_RC.h"  //用到了这里的ch_watch_dog_feed(Chan);  到时候改掉

#include "Bsp_Uart.h" //sbus需要用到串口3

union PPM  RC_PPM;
//RCData_t   SbusData;

//static u16 cwd_cnt[10] ;
//u8 chn_en_bit = 0;
//void ch_watch_dog_feed(u8 ch_n)
//{
//	ch_n = LIMIT(ch_n,0,7);
//	cwd_cnt[ch_n] = 0;
//}

/**********************************************************************************************************
*函 数 名: PPM_Cal
*功能说明: PPM通道数据计算
*形    参: 无
*返 回 值: 无
*关于 PPM：PPM信号把多路PWM信号调制到一路通道上，标准刷新率是50Hz（周期20ms），每路脉宽变化范围是1000us~2000us。
					1. 方向、油门之类的双向控制，中间值是1500us，两个方向的极值分别是1000us和2000us；
					2. 模式切换按钮，分别在1000us和2000us之间切换。
					3. 无刷电调没有方向，在1000us时油门为0，2000us时油门最大
PPM信号周期最后有一个长时间的低电平，而且两个相邻通道间不一定是紧挨着的。因此PPM_Decode()直接获得的脉宽不一定是通道数据，需要调用PPM_Cal函数进一步确认。
PPM_Cal中首先判断脉宽是否超过5000us（标志一个PPM周期结束），超过了就准备从0通道开始重新记录各通道脉宽；
否则，进一步判断脉宽是否在合理范围内（PULSE_MIN~PULSE_MAX），
如果都没问题，说明读取到的确实是一个通道数据，给通道看门狗喂狗ch_watch_dog_feed(Chan)，
并把脉宽记录到RC_PPM.Captures数组中，等待进一步处理。
**********************************************************************************************************/
static void PPM_Cal(uint32_t  PulseHigh)
{
    static uint8_t PPM_Channel = 0;
    /*脉宽高于一定值说明一帧数据已经结束*/
    if(PulseHigh > 5000)
    {
        /*一帧数据解析完成*/        
        PPM_Channel = 0;
    }
    else
    {
		/*脉冲高度正常,PPM信号是把多路PWM波压缩到一路中的编码方式，通常20ms为一个周期，用一系列高电平脉冲之间的间隔时间表示每一路PWM波的脉宽
单路信号最长是2000us，周期20ms，所以理论上可以容纳10路。而由于需要进行同步，实际上遥控器最多只能容纳9路信号，
			每个周期的最后有一段较长时间的低电平（至少2ms），单片机通过它判断一个PPM周期结束			
			
			*/
			//航模接收机输出周期20ms，脉宽1000us~2000us之间的pwm信号
        if (PulseHigh > PULSE_MIN && PulseHigh < PULSE_MAX)  //这里限制800-2200
        {
            if(PPM_Channel < 16) /* 通道读取正常，给通道PPM_Channel喂狗 */
            {
							ch_watch_dog_feed(PPM_Channel);  //通道看门狗，做了限制通道数8与cwd_cnt[ch_n]清零
              RC_PPM.Captures[PPM_Channel++] = PulseHigh;
            }
        }
    }
}

/*******************************************************************************************************
*函 数 名: PPM_Decode
*功能说明: PPM解码，把每个PWM脉宽分离出来
*形    参: 无
*返 回 值: 无
*关于 PPM：PPM信号把多路PWM信号调制到一路通道上，标准刷新率是50Hz（周期20ms），每路脉宽变化范围是1000us~2000us。
					1. 方向、油门之类的双向控制，中间值是1500us，两个方向的极值分别是1000us和2000us；
					2. 模式切换按钮，分别在1000us和2000us之间切换。
					3. 无刷电调没有方向，在1000us时油门为0，2000us时油门最大
PPM_Decode()是一个中断服务函数，当PPM输入引脚捕获到高电平脉冲上升沿时触发，在这里检查计数器计数值，
并和上次进中断的计数值做差，从而获得一个通道对应的脉宽（单位us），注意一下过零点处理
******************************************************************************************************/
static void PPM_Decode(void)
{
	
	static uint32_t	PeriodVal1,PeriodVal2 = 0;
	static uint32_t PulseHigh;
	/*清除中断标志*/
	ROM_TimerIntClear( WTIMER1_BASE , TIMER_CAPB_EVENT );
	/*获取捕获值*/	
	PeriodVal1 = ROM_TimerValueGet( WTIMER1_BASE , TIMER_B );
	/* 计算高电平持续时间，1对应1us，注意过零点处理 */
	if( PeriodVal1 > PeriodVal2 )
		PulseHigh =  (PeriodVal1 - PeriodVal2) /80;
	else
		PulseHigh =  (PeriodVal1  - PeriodVal2 + 0xffffff)/80;
		PeriodVal2 = PeriodVal1;
		PPM_Cal(PulseHigh);	
	
//	static uint32_t	PeriodVal1,PeriodVal2 = 0;
//	static uint32_t PulseHigh;
//	/*清除中断标志*/
//	ROM_TimerIntClear( WTIMER0_BASE , TIMER_CAPB_EVENT );
//	/*获取捕获值*/	
//	PeriodVal1 = ROM_TimerValueGet( WTIMER0_BASE , TIMER_B );
//	if( PeriodVal1 > PeriodVal2 )
//		PulseHigh =  (PeriodVal1 - PeriodVal2) /80;
//	else
//		PulseHigh =  (PeriodVal1  - PeriodVal2 + 0xffffff)/80;
//		PeriodVal2 = PeriodVal1;
//		PPM_Cal(PulseHigh); //计算PPM的值，也就是脉冲宽度	
}

/*
这里把PC7配置为输入捕获，捕获模式为上升沿加计时，计时频率为80MHz，计数范围0-0xffffff，具体分析参考TM4C123G学习记录(7)–输入捕获
注意中断的配置，当发生捕获事件（检测到上升沿）时，执行中断服务函数PPM_Decode
*/
void Drv_PpmInit(void)
{
	ROM_SysCtlPeripheralEnable(PPM_SYSCTL);/*启动GPIOC*/
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_WTIMER1);/*启动wide timer 1 (32/64 bit)*/
	/*GPIOC配置为定时器捕获模式*/
	ROM_GPIOPinTypeTimer(PPM_PORTS, PPM_PIN);
	ROM_GPIOPinConfigure(PPM_FUNCTION);
	/*配置定时器5B为捕获上升沿*/	/*配置定时器5B为捕获上升沿,边沿加计时模式*/
	ROM_TimerConfigure( WTIMER1_BASE ,TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_CAP_TIME_UP ); 
	ROM_TimerControlEvent(WTIMER1_BASE,TIMER_B,TIMER_EVENT_POS_EDGE);	
	/*计时范围0-0xffffff，计数频率同系统频率80M*/
	ROM_TimerLoadSet( WTIMER1_BASE , TIMER_B , 0xffff );
//注意这个函数，这个8位的预分频寄存器，只有单次或周期的定时是真正的预分频寄存器，这里做输入捕获，其实是把这8位当成WTIMER1B的高8位了，从而扩展了捕获时的计数范围到24位	
	ROM_TimerPrescaleSet( WTIMER1_BASE , TIMER_B , 0xff );
	/*开启定时器中断*/
	TimerIntRegister(WTIMER1_BASE,  TIMER_B , PPM_Decode);	//定义PPM_Decode 为中断函数
	ROM_IntPrioritySet( INT_WTIMER1B , USER_INT6);
	ROM_TimerIntEnable( WTIMER1_BASE , TIMER_CAPB_EVENT);
	ROM_TimerEnable( WTIMER1_BASE, TIMER_B );
	ROM_IntEnable( INT_WTIMER1B );


	
//	ROM_SysCtlPeripheralEnable(PPM_SYSCTL);
//	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_WTIMER0);
//	/*GPIOC配置为定时器捕获模式*/
//	ROM_GPIOPinTypeTimer(PPM_PORTS, PPM_PIN);
//	ROM_GPIOPinConfigure(PPM_FUNCTION);
//	/*配置定时器5B为捕获上升沿*/
//	ROM_TimerConfigure( WTIMER0_BASE ,TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_CAP_TIME_UP ); 
//	ROM_TimerControlEvent(WTIMER0_BASE,TIMER_B,TIMER_EVENT_POS_EDGE);	
//	ROM_TimerLoadSet( WTIMER0_BASE , TIMER_B , 0xffff );
//	ROM_TimerPrescaleSet( WTIMER0_BASE , TIMER_B , 0xff );
//	/*开启定时器中断*/
//	TimerIntRegister(WTIMER0_BASE,  TIMER_B , PPM_Decode);	
//	ROM_IntPrioritySet( INT_WTIMER0B , USER_INT6);
//	ROM_TimerIntEnable( WTIMER0_BASE , TIMER_CAPB_EVENT);
//	ROM_TimerEnable( WTIMER0_BASE, TIMER_B );
//	ROM_IntEnable( INT_WTIMER0B );
//	
	
	
}


u16 Rc_Sbus_In[16]; //SBUS接受的数据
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
//static void Sbus_Decode(uint8_t data)
//{
//	static uint8_t i;
//    static uint8_t DataCnt  = 0;
//	static uint8_t SUBS_RawData[25];
//	/*接收数据*/
//	 SUBS_RawData[DataCnt++]=data;  
//    /*每帧数据长度为25*/
//    if(DataCnt >= 25)
//    {
//        /*判断帧头帧尾是否正确 只要有一个不正确就退出函数*/
//        if(SUBS_RawData[0] == 0x0F && SUBS_RawData[24] == 0)
//		{
//			DataCnt = 0;
//			Rc_Sbus_In[0] = (s16)(SUBS_RawData[2] & 0x07) << 8 | SUBS_RawData[1];
//			Rc_Sbus_In[1] = (s16)(SUBS_RawData[3] & 0x3f) << 5 | (SUBS_RawData[2] >> 3);
//			Rc_Sbus_In[2] = (s16)(SUBS_RawData[5] & 0x01) << 10 | ((s16)SUBS_RawData[4] << 2) | (SUBS_RawData[3] >> 6);
//			Rc_Sbus_In[3] = (s16)(SUBS_RawData[6] & 0x0F) << 7 | (SUBS_RawData[5] >> 1);
//			Rc_Sbus_In[4] = (s16)(SUBS_RawData[7] & 0x7F) << 4 | (SUBS_RawData[6] >> 4);
//			Rc_Sbus_In[5] = (s16)(SUBS_RawData[9] & 0x03) << 9 | ((s16)SUBS_RawData[8] << 1) | (SUBS_RawData[7] >> 7);
//			Rc_Sbus_In[6] = (s16)(SUBS_RawData[10] & 0x1F) << 6 | (SUBS_RawData[9] >> 2);
//			Rc_Sbus_In[7] = (s16)SUBS_RawData[11] << 3 | (SUBS_RawData[10] >> 5);
//			
//			Rc_Sbus_In[8] = (s16)(SUBS_RawData[13] & 0x07) << 8 | SUBS_RawData[12];
//			Rc_Sbus_In[9] = (s16)(SUBS_RawData[14] & 0x3f) << 5 | (SUBS_RawData[13] >> 3);
//			Rc_Sbus_In[10] = (s16)(SUBS_RawData[16] & 0x01) << 10 | ((s16)SUBS_RawData[15] << 2) | (SUBS_RawData[14] >> 6);
//			Rc_Sbus_In[11] = (s16)(SUBS_RawData[17] & 0x0F) << 7 | (SUBS_RawData[16] >> 1);
//			Rc_Sbus_In[12] = (s16)(SUBS_RawData[18] & 0x7F) << 4 | (SUBS_RawData[17] >> 4);
//			Rc_Sbus_In[13] = (s16)(SUBS_RawData[20] & 0x03) << 9 | ((s16)SUBS_RawData[19] << 1) | (SUBS_RawData[18] >> 7);
//			Rc_Sbus_In[14] = (s16)(SUBS_RawData[21] & 0x1F) << 6 | (SUBS_RawData[20] >> 2);
//			Rc_Sbus_In[15] = (s16)SUBS_RawData[22] << 3 | (SUBS_RawData[21] >> 5);
//				//标志位,低四位保留，位7：6表示两个开关通道（通道17和18）
//				//位5表示帧丢失，接收机红色LED亮起，我的理解是，如果这一位为1，表示这一帧信号出问题了，接收机红色LED亮起。
//				//位4表示故障保护激活，意思应该是说如果这一位为1，激活接受方故障保护（失控标记）			
//			sbus_flag = SUBS_RawData[23];
//			/*一帧数据解析完成*/
//			
//			//user
//			//
//			if(sbus_flag & 0x10)
//			{
//				//如果有数据且能接收到有失控标记，则不处理，转嫁成无数据失控。
//			}
//			else
//			{
//				//否则有数据就喂狗
//				for(u8 i = 0;i < 8;i++)//原RC接收程序只设计了8个通道
//				{
//  				ch_watch_dog_feed(i);  //通道看门狗，做了限制通道数最大8与cwd_cnt[ch_n]清零
//				}
//			}			
//		}
//		/*帧头或帧尾出错,数据整体前移1位，下一位数据将加入在数组最后再次凑足一帧（25byte）*/
//		else
//		{
//			for( i=0; i<24;i++)
//				SUBS_RawData[i] = SUBS_RawData[i+1];
//			DataCnt = 24;
//		}
//	}
//}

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
			Rc_Sbus_In[0] = (s16)(SUBS_RawData[2] & 0x07) << 8 | SUBS_RawData[1];
			Rc_Sbus_In[1] = (s16)(SUBS_RawData[3] & 0x3f) << 5 | (SUBS_RawData[2] >> 3);
			Rc_Sbus_In[2] = (s16)(SUBS_RawData[5] & 0x01) << 10 | ((s16)SUBS_RawData[4] << 2) | (SUBS_RawData[3] >> 6);
			Rc_Sbus_In[3] = (s16)(SUBS_RawData[6] & 0x0F) << 7 | (SUBS_RawData[5] >> 1);
			Rc_Sbus_In[4] = (s16)(SUBS_RawData[7] & 0x7F) << 4 | (SUBS_RawData[6] >> 4);
			Rc_Sbus_In[5] = (s16)(SUBS_RawData[9] & 0x03) << 9 | ((s16)SUBS_RawData[8] << 1) | (SUBS_RawData[7] >> 7);
			Rc_Sbus_In[6] = (s16)(SUBS_RawData[10] & 0x1F) << 6 | (SUBS_RawData[9] >> 2);
			Rc_Sbus_In[7] = (s16)SUBS_RawData[11] << 3 | (SUBS_RawData[10] >> 5);
			
			Rc_Sbus_In[8] = (s16)(SUBS_RawData[13] & 0x07) << 8 | SUBS_RawData[12];
			Rc_Sbus_In[9] = (s16)(SUBS_RawData[14] & 0x3f) << 5 | (SUBS_RawData[13] >> 3);
			Rc_Sbus_In[10] = (s16)(SUBS_RawData[16] & 0x01) << 10 | ((s16)SUBS_RawData[15] << 2) | (SUBS_RawData[14] >> 6);
			Rc_Sbus_In[11] = (s16)(SUBS_RawData[17] & 0x0F) << 7 | (SUBS_RawData[16] >> 1);
			Rc_Sbus_In[12] = (s16)(SUBS_RawData[18] & 0x7F) << 4 | (SUBS_RawData[17] >> 4);
			Rc_Sbus_In[13] = (s16)(SUBS_RawData[20] & 0x03) << 9 | ((s16)SUBS_RawData[19] << 1) | (SUBS_RawData[18] >> 7);
			Rc_Sbus_In[14] = (s16)(SUBS_RawData[21] & 0x1F) << 6 | (SUBS_RawData[20] >> 2);
			Rc_Sbus_In[15] = (s16)SUBS_RawData[22] << 3 | (SUBS_RawData[21] >> 5);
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
  				ch_watch_dog_feed(i);  //通道看门狗，做了限制通道数最大8与cwd_cnt[ch_n]清零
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

/*
UART3的FIFO深度配置为2，接收数据时稍微缓冲了一下，然后进入中断服务函数Sbus_IRQHandler
在中断函数中，取出收到的每一个字节，调用Sbus_Decode进行解码。在Sbus_Decode中，先把数据填入SUBS_RawData数组，凑足一帧长度后才能尝试解码。
解码时，先判断帧头帧尾，如果不匹配，就把数据整体前移，在末尾添加新数据，直到匹配为止。
匹配后就按照SBUS协议进行数据拼接，把数据暂存在Rc_Sbus_In中等待进一步处理，并且给通道看门狗喂狗ch_watch_dog_feed(Chan)
*/

static void Sbus_IRQHandler(void)
{
	uint8_t com_data;	
	/*获取中断标志 原始中断状态 屏蔽中断标志*/		
	uint32_t flag = ROM_UARTIntStatus(SBUS_UART,1);
	/*清除中断标志*/
	ROM_UARTIntClear(SBUS_UART,flag);
	ROM_UARTRxErrorClear( SBUS_UART );
	/*判断FIFO是否还有数据*/
	while(ROM_UARTCharsAvail(SBUS_UART))			
	{		
		com_data=UART3->DR;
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

void Drv_SbusInit(void)
{
	ROM_SysCtlPeripheralEnable(SBUS_SYSCTL);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART3);
	/*GPIO的UART模式配置*/
	ROM_GPIOPinConfigure(UART3_RX);
	ROM_GPIOPinTypeUART( UART3_PORT ,UART3_PIN_RX );
	/*配置串口的波特率和时钟源*/
	ROM_UARTConfigSetExpClk( SBUS_UART ,SysCtlClockGet(), SBUS_BAUDRATE ,UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_TWO | UART_CONFIG_PAR_EVEN );
	/*FIFO设置*/	
	ROM_UARTFIFOLevelSet( SBUS_UART , UART_FIFO_TX1_8 , UART_FIFO_RX1_8 );
	ROM_UARTFIFOEnable(SBUS_UART);
	/*使能串口*/
	ROM_UARTEnable( SBUS_UART );
	/*串口中断配置与使能*/		
	UARTIntRegister( SBUS_UART , Sbus_IRQHandler );  //Sbus_IRQHandler 中断服务函数
	ROM_IntPrioritySet( INT_UART3 , USER_INT6 );
	ROM_UARTIntEnable( SBUS_UART , UART_INT_RX | UART_INT_OE );
}
