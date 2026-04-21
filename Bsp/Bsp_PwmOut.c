#include "Bsp_PwmOut.h"
#include "pwm.h"
#include "hw_types.h"
#include "hw_gpio.h"


void Bsp_Pwm_OutInit(void)
{
	//是能PWM时钟
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_PWM0 );	//PWM0模块
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_PWM1 );	//PWM1模块	
	
	//使能GPIO时钟
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_GPIOA );
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_GPIOG );
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_GPIOF );
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_GPIOH );
	ROM_SysCtlPeripheralEnable( SYSCTL_PERIPH_GPIOE );	
	
	//设置PWM时钟频率
	/* 64分频，80M/64=1.25Mhz,分辨时间为0.8us 精度为0.8*/
	ROM_SysCtlPWMClockSet(SYSCTL_PWMDIV_64); 
	ROM_SysCtlDelay(2);
	
	//将PWM信号分配至对应IO
	//M0PWM配置 
	ROM_GPIOPinConfigure(M0TO_PWM1_FUNCTION);//设置为PWM模式
	ROM_GPIOPinConfigure(M0TO_PWM2_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM3_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM4_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM5_FUNCTION);//设置为PWM模式
	ROM_GPIOPinConfigure(M0TO_PWM6_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM7_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM8_FUNCTION);
	//M1PWM配置
	ROM_GPIOPinConfigure(M0TO_PWM9_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM10_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM11_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM12_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM13_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM14_FUNCTION);
	ROM_GPIOPinConfigure(M0TO_PWM15_FUNCTION);
	
	
	
	
	//使能引脚复用的PWM功能
	//M0PWM0-7使用PH0-PH7
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_7);//M0PWM0-7
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_6);//
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_5);//
	ROM_GPIOPinTypePWM(GPIOE_BASE, GPIO_PIN_4);//
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_3);//
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_2);//
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_1);//
	ROM_GPIOPinTypePWM(GPIOH_BASE, GPIO_PIN_0);//
	//M1PWM0-PG2  M1PWM1-PG3
	//M1PWM2-PA6
	//M1PWM4-7 PF0-PF3
	ROM_GPIOPinTypePWM(GPIOG_BASE, GPIO_PIN_2);//
	ROM_GPIOPinTypePWM(GPIOG_BASE, GPIO_PIN_3);//
	ROM_GPIOPinTypePWM(GPIOA_BASE, GPIO_PIN_6);//
	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_0);//
	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_1);//
	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_2);//
	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_3);//
	
	
	/*PF0解锁操作*/
	HWREG(GPIOF_BASE + GPIO_O_LOCK) = GPIO_LOCK_KEY; 
	HWREG(GPIOF_BASE + GPIO_O_CR) = GPIO_PIN_0;
	HWREG(GPIOF_BASE + GPIO_O_LOCK) = 0x00;
	
//	ROM_GPIOPinConfigure(M0TO_PWM5_FUNCTION);
//	ROM_GPIOPinConfigure(M0TO_PWM6_FUNCTION);
//	ROM_GPIOPinConfigure(M0TO_PWM7_FUNCTION);
//	ROM_GPIOPinConfigure(M0TO_PWM8_FUNCTION);
//	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_0);//M1PWM4
//	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_1);//M1PWM5
//	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_2);//M1PWM6
//	ROM_GPIOPinTypePWM(GPIOF_BASE, GPIO_PIN_3);//M1PWM7
	
//	ROM_GPIOPinConfigure(HEAT_PWM_FUNCTION);
//	ROM_GPIOPinTypePWM(GPIOA_BASE, GPIO_PIN_7);//M1PWM3

  //配置定时器工作模式
  
	/*将PWM发生器配置为倒计时模式，并立即更新参数(不用等同步信号)，一个PWM_GEN_X可产生2路独立PWM*/
	/*在倒数模式下，从一个值开始计数到零，然后复位到预设值，	产生左对齐的PWM信号(即产生的两个PWM信号的上升沿同时发生)。
	在计数up/down模式下，从0开始计数到预设值，再重新计数到0，	然后重复这个过程，产生中心化的PWM信号(即产生的PWM信号的高/低周期的中间同时发生)。*/
	ROM_PWMGenConfigure(PWM0_BASE, PWM_GEN_0, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	ROM_PWMGenConfigure(PWM0_BASE, PWM_GEN_1, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	ROM_PWMGenConfigure(PWM0_BASE, PWM_GEN_2, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	ROM_PWMGenConfigure(PWM0_BASE, PWM_GEN_3, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	
	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_0, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_1, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_2, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_3, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
	
	
	//加热PWM使用M1PWM3 PWM1GEN1模块 引脚为PA7
	
//	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_1, PWM_GEN_MODE_UP_DOWN | PWM_GEN_MODE_NO_SYNC);//DD 加热的这路PWM3
//	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_2, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
//	ROM_PWMGenConfigure(PWM1_BASE, PWM_GEN_3, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);

	/*周期为0.8us*3125=2500us=2.5ms(400 Hz)，1.25Mhz/3125 = 400*/
	ROM_PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, PWM_PERIOD_MAX); 
	ROM_PWMGenPeriodSet(PWM0_BASE, PWM_GEN_1, PWM_PERIOD_MAX);
	ROM_PWMGenPeriodSet(PWM0_BASE, PWM_GEN_2, PWM_PERIOD_MAX); 
	ROM_PWMGenPeriodSet(PWM0_BASE, PWM_GEN_3, PWM_PERIOD_MAX);	
	
	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_0, PWM_PERIOD_MAX); 
	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_1, PWM_PERIOD_MAX);
	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_2, PWM_PERIOD_MAX); 
	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_3, PWM_PERIOD_MAX);	
	
//	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_1, PWM_PERIOD_MAX); //DD 加热的这路PWM3

//	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_2, PWM_PERIOD_MAX); 
//	ROM_PWMGenPeriodSet(PWM1_BASE, PWM_GEN_3, PWM_PERIOD_MAX);

	/*使能定时器*/	
	ROM_PWMGenEnable(PWM0_BASE, PWM_GEN_0);
	ROM_PWMGenEnable(PWM0_BASE, PWM_GEN_1);
	ROM_PWMGenEnable(PWM0_BASE, PWM_GEN_2);
	ROM_PWMGenEnable(PWM0_BASE, PWM_GEN_3);	

	ROM_PWMGenEnable(PWM1_BASE, PWM_GEN_0);
	ROM_PWMGenEnable(PWM1_BASE, PWM_GEN_1);
	ROM_PWMGenEnable(PWM1_BASE, PWM_GEN_2);
	ROM_PWMGenEnable(PWM1_BASE, PWM_GEN_3);



	/* 使能输出 */
	ROM_PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT | PWM_OUT_2_BIT | PWM_OUT_3_BIT | PWM_OUT_4_BIT | PWM_OUT_5_BIT | PWM_OUT_6_BIT | PWM_OUT_7_BIT, true);
	ROM_PWMOutputState(PWM1_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT | PWM_OUT_2_BIT | PWM_OUT_4_BIT | PWM_OUT_5_BIT | PWM_OUT_6_BIT | PWM_OUT_7_BIT, true);	
	
//	ROM_PWMOutputState(PWM1_BASE, PWM_OUT_4_BIT | PWM_OUT_5_BIT | PWM_OUT_6_BIT | PWM_OUT_7_BIT, true);
//	
//	ROM_PWMOutputState(PWM1_BASE, PWM_OUT_3_BIT, true);
	
//	/* 拉低所有输出 */	
//	Bsp_Heat_Set(0);  //加热的1路PWM
	for ( u8 i=0; i<15; i++)
	{
		Bsp_Motor_PWMSet(i, 0);   //其他常规输出的8路PWM-
	}
}
/**********************************************************************************************************
*函 数 名: Drv_MotorPWMSet
*功能说明: 电机PWM输出值设置
*形    参: PWM值（0-1000）  对应输出1250-2500(1--2ms)
*返 回 值: 无
*备    注:方波的周期(已配置为400hz 2.5ms)
*         决定方波的占空比(按照PWM协议应该为1250/3125     ~   2500/3125)
											40%(最低油门) ~   80%(最高油门)，1ms脉宽--2ms脉宽。
电调识别的主要是PWM的脉宽1ms-2ms,也就是1ms认为油门是最小值，2ms认为油门是最大值
**********************************************************************************************************/
void Bsp_Motor_PWMSet(uint8_t Motor,uint16_t PwmValue)
{
	/*使用PWM协议解析*/
  u16 tempval ;
	if(PwmValue>999) PwmValue = 999;
	tempval = 1.25f*PwmValue+1250.0f;//0-1000对应1250-2500
	/*配置比较捕获寄存器的预装载值*/
	if(Motor == 0)
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_0,tempval);
	if(Motor == 1)
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_1,tempval);
	if(Motor == 2)	
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_2,tempval);
	if(Motor == 3)	
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_3,tempval);
	if(Motor == 4)	
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_4,tempval);
	if(Motor == 5)	
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_5,tempval);
	if(Motor == 6)	
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_6,tempval);
	if(Motor == 7)	
		ROM_PWMPulseWidthSet(PWM0_BASE,PWM_OUT_7,tempval);
	if(Motor == 8)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_0,tempval);
	if(Motor == 9)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_1,tempval);
	if(Motor == 10)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_2,tempval);
	if(Motor == 11)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_4,tempval);
	if(Motor == 12)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_5,tempval);
	if(Motor == 13)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_6,tempval);
	if(Motor == 14)	
		ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_7,tempval);
}
/**********************************************************************************************************
*函 数 名: Drv_HeatSet
*功能说明: 加热PWM输出值设置
*形    参: PWM值（0-1000），这里缩小了1000倍
*返 回 值: 无
*备    注:方波的周期(已配置为400hz 2.5ms)
**********************************************************************************************************/
void Bsp_Heat_Set(u16 val)
{
	u16 tmpval = PWM_PERIOD_MAX  * val / 1000;
	if(tmpval > (PWM_PERIOD_MAX-1))
		tmpval = (PWM_PERIOD_MAX-1);
	ROM_PWMPulseWidthSet(PWM1_BASE,PWM_OUT_3,tmpval);	
}


