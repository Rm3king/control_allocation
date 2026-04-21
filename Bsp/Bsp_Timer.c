#include "Bsp_Timer.h"

#include "Bsp_Led.h" //用来测试LED
#include "APP_Scheduler.h"

static uint32_t Timer1_count1;
void Timer1_IntHandler(void)
{
//	INT_1ms_Task();
	ROM_TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);//清零使能定时器1溢出中断
	Timer1_count1++;
	if(Timer1_count1>=500)
	{
	  Timer1_count1 = 0;
//		led_Toggle(LED_2);
	}
}

// Timer1_Init(80000);			//定时器1产品1MS周期中断
void Timer1_Init(uint32_t load)
{
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER1);//使能定时器1外设
	
	// Configure the two 32-bit periodic timers.
	ROM_TimerConfigure(TIMER1_BASE, TIMER_CFG_PERIODIC); //使能定时器1,TIMER_CFG_PERIODIC:全宽度(两个16连接)32位周期定时器
	ROM_TimerLoadSet(TIMER1_BASE, TIMER_A, load);//定时器1由TIMER_A调整(当定时器被配置为全宽操作时，只应该使用TIMER_A),
	//load 为加载值，由系统时钟/加载值=周期中断，例如80Mhz主频，此时load为80000，则为1秒1000次的中断
	
	TimerIntRegister(TIMER1_BASE,TIMER_A, Timer1_IntHandler);//注册中断服务函数为Timer1_IntHandler()
	ROM_IntEnable(INT_TIMER1A);//使能定时器1中断
	ROM_TimerIntEnable(TIMER1_BASE, TIMER_TIMA_TIMEOUT);//使能定时器1溢出中断

	ROM_TimerEnable(TIMER1_BASE, TIMER_A);//使能定时器1

 ROM_IntPrioritySet(INT_TIMER1A, 1);  //设置中断优先级，USER_INT值越小，中断优先级越高
	
	ROM_IntMasterEnable();  //使能启用处理器中断
}

static uint64_t Sys_count1 = 0;
void SysTick_Init(uint32_t load)
{
	if(load == 0) //避免为0的情况
		load = 1;
	ROM_SysTickPeriodSet(ROM_SysCtlClockGet()/load);  //1ms进一次中断
	ROM_SysTickIntEnable();
	ROM_SysTickEnable();
}

void SysTick_Handler(void) //startup_TM4C123.s中已经定义好
{
//	Sys_count1++;
//	if(Sys_count1>=500)  //测试一下，以500ms周期翻转
//	{
//	  Sys_count1 = 0;
//		led_Toggle(LED_1);
//	}
	//利用定时器的1ms中断做1ms任务
	INT_1ms_Task();	
	
}

void TM4C_DelayMs(u32 time)//ms延时函数，要求必须先开SysTick？
{
	ROM_SysCtlDelay(80000 * time /3);
}

/*******************************************************************************************************
*功能说明: PPM解码，把每个PWM脉宽分离出来
*形    参: 无
*返 回 值: 无
*关于 PPM：PPM信号把多路PWM信号调制到一路通道上，标准刷新率是50Hz（周期20ms），每路脉宽变化范围是1000us~2000us。
					1. 方向、油门之类的双向控制，中间值是1500us，两个方向的极值分别是1000us和2000us；
					2. 模式切换按钮，分别在1000us和2000us之间切换。
					3. 无刷电调没有方向，在1000us时油门为0，2000us时油门最大
WT1CCP1_PPM_IntHandler()是一个中断服务函数，当PPM输入引脚捕获到高电平脉冲上升沿时触发，在这里检查计数器计数值，
并和上次进中断的计数值做差，从而获得一个通道对应的脉宽（单位us），注意一下过零点处理
******************************************************************************************************/
//static void WT1CCP1_PPM_IntHandler(void)
//{
//	
//	static uint32_t	PeriodVal1,PeriodVal2 = 0;
//	static uint32_t PulseHigh;
//	/*清除中断标志*/
//	ROM_TimerIntClear( WTIMER1_BASE , TIMER_CAPB_EVENT );
//	/*获取捕获值,用于用于16/32位定时器的全宽和半宽模式，以及32/64位定时器的半宽模式*/	
//	PeriodVal1 = ROM_TimerValueGet( WTIMER1_BASE , TIMER_B );
//	/* 计算高电平持续时间，1对应1us，注意过零点处理 */
//	if( PeriodVal1 > PeriodVal2 )
//		PulseHigh =  (PeriodVal1 - PeriodVal2) /80;
//	else
//		PulseHigh =  (PeriodVal1  - PeriodVal2 + 0xffffff)/80;//过零点，则加上整周期
//		PeriodVal2 = PeriodVal1;
//		PPM_Cal(PulseHigh);	
//}

static void WT1CCP0_PPM_IntHandler(void)
{
	
	static uint32_t	PeriodVal1,PeriodVal2 = 0;
	static uint32_t PulseHigh;
	/*清除中断标志*/
	ROM_TimerIntClear( WTIMER1_BASE , TIMER_CAPB_EVENT );
	/*获取捕获值,用于用于16/32位定时器的全宽和半宽模式，以及32/64位定时器的半宽模式*/	
	PeriodVal1 = ROM_TimerValueGet( WTIMER1_BASE , TIMER_B );
	/* 计算高电平持续时间，1对应1us，注意过零点处理 */
	if( PeriodVal1 > PeriodVal2 )
		PulseHigh =  (PeriodVal1 - PeriodVal2) /80;
	else
		PulseHigh =  (PeriodVal1  - PeriodVal2 + 0xffffff)/80;//过零点，则加上整周期
		PeriodVal2 = PeriodVal1;
		PPM_Cal(PulseHigh);	
}

/*
这里把PC7配置为输入捕获，对应 WT1CCP1,捕获模式为上升沿加计时，计时频率为80MHz，计数范围0-0xffffff，具体分析参考TM4C123G学习记录(7)–输入捕获
注意中断的配置，当发生捕获事件（检测到上升沿）时，执行中断服务函数PPM_Decode
*/
void RC_PPm_Init(void)
{
	ROM_SysCtlPeripheralEnable(PPM_SYSCTL);/*启动GPIOC*/  
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_WTIMER1);/*启动wide timer 1 (32/64 bit)*/
	/*GPIOC配置为定时器捕获模式*/
	ROM_GPIOPinTypeTimer(PPM_PORTS, PPM_PIN);   //设置为定时器管脚
	ROM_GPIOPinConfigure(PPM_FUNCTION);  //GPIO_PC7_WT1CCP1,设置为输入捕获
	/*配置定时器5B为捕获上升沿*/	/*配置定时器5B为捕获上升沿,边沿加计时模式*/
	//TIMER_CFG_SPLIT_PAIR:半宽带模式，分裂成两个16位定时器，此时一个宽定时器分为两个独立的子定时器TIMERA与TIMERB
	//半宽带时，使用TIMER_CFG_A_XX或TIMER_CFG_B_XX来进行配置
	
//	ROM_TimerConfigure( WTIMER1_BASE ,TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_CAP_TIME_UP ); 
//	ROM_TimerControlEvent(WTIMER1_BASE,TIMER_A,TIMER_EVENT_POS_EDGE);	//该功能用于配置在捕获模式下触发定时器的信号边缘,这里为用的是TIMER_B，捕获上升沿
//	/*计时范围0-0xffffff，计数频率同系统频率80M*/
//	ROM_TimerLoadSet( WTIMER1_BASE , TIMER_A , 0xffff );
//  //注意这个函数，这个8位的预分频寄存器，只有单次或周期的定时是真正的预分频寄存器，这里做输入捕获，其实是把这8位当成WTIMER1B的高8位了，从而扩展了捕获时的计数范围到24位	
//	//2 ^ 24 =16,777,216,80Mhz下，也有0.2S多
//	ROM_TimerPrescaleSet( WTIMER1_BASE , TIMER_A , 0xff );
///*
//个定时器，有16bit/32bit两种模式，16bit模式时一个定时器会分裂成两个独立的16bit定时器，这样最多就有16个16bit的定时器可以使用，
//	当16bit的定时器使用时可以有个8bit的分频系数可以进行设置，根据设置的分频系数和定时值来确定定时时间。
//	当作32bit定时器时就没有分频系数的设置了，当然32bit的定时器也不需要用到分频系数这个设置，
//	32bit的定时值对于80M的主频来说本身就能定时很长的时间了。
//	不管是16bit还是32bit的定时器都可以设置定时模式为单次模式还是周期模式，计数方式是向下计数还是向上计数。
//	*/	
//	
//	/*开启定时器中断*/
//	TimerIntRegister(WTIMER1_BASE,  TIMER_A , WT1CCP0_PPM_IntHandler);	//定义WT1CCP1_PPM_IntHandler为中断函数
//	ROM_IntPrioritySet( INT_WTIMER1A , USER_INT6);//
//	ROM_TimerIntEnable( WTIMER1_BASE , TIMER_CAPA_EVENT);
//	ROM_TimerEnable( WTIMER1_BASE, TIMER_A );
//	ROM_IntEnable( INT_WTIMER1A );


	ROM_TimerConfigure( WTIMER1_BASE ,TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_CAP_TIME_UP ); 
	ROM_TimerControlEvent(WTIMER1_BASE,TIMER_B,TIMER_EVENT_POS_EDGE);	//该功能用于配置在捕获模式下触发定时器的信号边缘,这里为用的是TIMER_B，捕获上升沿
	/*计时范围0-0xffffff，计数频率同系统频率80M*/
	ROM_TimerLoadSet( WTIMER1_BASE , TIMER_B , 0xffff );
  //注意这个函数，这个8位的预分频寄存器，只有单次或周期的定时是真正的预分频寄存器，这里做输入捕获，其实是把这8位当成WTIMER1B的高8位了，从而扩展了捕获时的计数范围到24位	
	//2 ^ 24 =16,777,216,80Mhz下，也有0.2S多
	ROM_TimerPrescaleSet( WTIMER1_BASE , TIMER_B , 0xff );
/*
个定时器，有16bit/32bit两种模式，16bit模式时一个定时器会分裂成两个独立的16bit定时器，这样最多就有16个16bit的定时器可以使用，
	当16bit的定时器使用时可以有个8bit的分频系数可以进行设置，根据设置的分频系数和定时值来确定定时时间。
	当作32bit定时器时就没有分频系数的设置了，当然32bit的定时器也不需要用到分频系数这个设置，
	32bit的定时值对于80M的主频来说本身就能定时很长的时间了。
	不管是16bit还是32bit的定时器都可以设置定时模式为单次模式还是周期模式，计数方式是向下计数还是向上计数。
	*/	
	
	/*开启定时器中断*/
	TimerIntRegister(WTIMER1_BASE,  TIMER_B , WT1CCP0_PPM_IntHandler);	//定义WT1CCP1_PPM_IntHandler为中断函数
	ROM_IntPrioritySet( INT_WTIMER1B , USER_INT6);//
	ROM_TimerIntEnable( WTIMER1_BASE , TIMER_CAPB_EVENT);
	ROM_TimerEnable( WTIMER1_BASE, TIMER_B );
	ROM_IntEnable( INT_WTIMER1B );
}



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
union PPM_Union  RC_PPM_Data;
static void PPM_Cal(uint32_t  PulseHigh)
{
    static uint8_t PPM_Channel = 0;
    /*脉宽高于一定值说明一帧数据已经结束，这里设定为5ms*/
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
//							ch_watch_dog_feed(PPM_Channel);  //通道看门狗，做了限制通道数8与cwd_cnt[ch_n]清零
              RC_PPM_Data.Captures[PPM_Channel++] = PulseHigh;
            }
        }
    }
}

