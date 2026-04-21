#include "bsp_test.h"
#include "Drv_icm20602.h"
#include "drv_ak8975.h"
#include "drv_spl06.h"

#include "DUT_FcData.h"
#include "DUT_Sensor_Basic.h"  //让传感器初始化，校准
#include "BSP_OLED.h"
#include "Bsp_W25Qxx.h"
#include "Bsp_PwmOut.h"
#include "Bsp_Uart.h"
#include "Bsp_usb.h"
#include "Bsp_GPIO.h"
#include "Drv_icm20602.h"
#include "Bsp_Adc.h"
#include "Drv_of.h"
#include "Drv_laser.h"

//#include "bsp_adc.h"
//#include "Bsp_Paramter.h"  //参数读取
////#include "Ano_RC.h"
////#include "Ano_FlightCtrl.h" //pid初始化
//#include "Bsp_PwmOut.h"
//#include "Bsp_RcIn.h"
//#include "Drv_UP_flow.h"



//u8 of_init_type; //初始化类别，用来标识光流，是匿名还是优像


void delay_ms(u16 count)
{
//  ROM_SysCtlDelay(count*(SysCtlClockGet()/3000)); //40M下
	ROM_SysCtlDelay(count*80000/3); //40M下
	//SysCtlDelay为3个指令周期长，但可被中断打断，不可作为精确延时
}

void BspInit(void)
{
	u8 count1=0;
	
	/*设置系统主频为80M*/
	ROM_SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL | SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);
//	ROM_SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL | SYSCTL_XTAL_16MHZ | SYSCTL_OSC_INT);
	
//	ROM_SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_XTAL_20MHZ | SYSCTL_OSC_MAIN);//
/*见手册222页Main Clock Tree，PLL先是到400MHz,然后进行了2分频，经过DIV400进入SYSDIV进行分频，所以系统时钟为200M/SYSCTL_SYSDIV
	这里200/2.5=80;  usb是480MHz分频8，	adc可以是25分频或者用sysclk..这里使用内部16Mhz
	*/	
	/*中断优先级组别设置*/
	NVIC_SetPriorityGrouping(0x03);
	/*开启浮点运算单元*/	
	ROM_FPULazyStackingEnable();
	ROM_FPUEnable();
/*
在计算中注意常数默认应改为float
计算公式中有些 x * 0.4这种的算式，这里直接使用的0.4在编译器中是默认为double类型的，导致很多运算不能用FPU执行，改成 0.4f 之后就正常了。		
*/

//	Tm4c_UsbCdcInit();		//开启USB时不能开启串口6
//	Tm4c_UsbCdcInit();		//开启USB,不好用，针对100脚PZ
//	delay_ms(200);
//	Tm4c_UsbCdcSend("This is a usb message!\r\n", 30 );//USB数据发送
	//先初始化数传串口，以便通信	
	
	Dvr_LedInit();  //初始化LED，并解锁了PF0和PD7

		for(count1=0;count1<2;count1++)//核心板上LED闪烁
		{
			Drv_LedOnOff(LED_1, LED_ON);			
			delay_ms(100);
			Drv_LedOnOff(LED_1, LED_OFF);
			delay_ms(100);			
		}
	Bsp_Key_Init();  //初始化按键PC2,上拉输入，注意此时外部也已经上拉	//,测试通过	
		
	Bsp_Adc0_Init();
		
	OLED_Init();
	OLED_Clear(); 
//	OLED_On();
//	OLED_Full();	
//		OLED_ShowCHinese(0,0,0);//中
//		OLED_ShowCHinese(18,0,1);//景
//		OLED_ShowCHinese(36,0,2);//园
//		OLED_ShowCHinese(54,0,3);//电
//		OLED_ShowCHinese(72,0,4);//子
//		OLED_ShowCHinese(90,0,5);//科
//		OLED_ShowCHinese(108,0,6);//技			
		



//TM4C飞控上预留有串口0，2，4，5，7。6和usb共用，用6则不用usb。
//此外扩展的PB0-1还可作为串口1,串口3作为sbus解码则会被占用	
//如果使用串口1	//此时不能使用作为按键或跳线帽，PB0和PB1此时作为串口1		
//测试发现串口6好用，其他不好用,这是飞控底板上串入了1K电阻与LED指示电路，导致低电平读取错误，断开指示灯解决问题
//	Drv_Uart0Init(115200);
//	Drv_Uart0SendBuf("This is Uart0 Test!\r\n",21);
//		
//	Drv_Uart2Init(115200);//解锁了PD7
//	Drv_Uart2SendBuf("This is Uart2 Test!\r\n",21);		
//		
//	Drv_Uart4Init(115200);//
//	Drv_Uart4SendBuf("This is Uart4 Test!\r\n",21);

//	Drv_Uart5Init(115200);//
//	Drv_Uart5SendBuf("This is Uart5 Test!\r\n",21);

//	Drv_Uart6Init(115200);//注意和USB共用了IO，用来与上位机通信
//	Drv_Uart6SendBuf("This is Uart6 Test!\r\n",21);

//	Drv_Uart7Init(115200);//PE0和PE1此时作为串口7
//	Drv_Uart7SendBuf("This is Uart7 Test!\r\n",21);

  
//	Timer1_Init(80000);			//定时器1产品1MS周期中断
//	SysTick_Init(1000);     //SysTick定时器1产品1MS周期中断

//  RC_PPm_Init(); //测试PPM,未好用

  RC_SBUS_Init(); //测试SBUS，好用


	//spi通信初始化
	Drv_Spi0Init();
	Drv_W25QXXCSPinInit();////	//初始化W25Q64片选管脚并置高，此时不工作,后续函数中，每次读写完都会置高，从而不占用	
	
////	//初始化ICM20602片选管脚并置高，此时不工作,后续函数中，每次读写完都会置高，从而不占用	
  Drv_Icm20602CSPinInit();
//	//初始化气压计片选管脚并置高，此时不工作,后续函数中，每次读写完都会置高，从而不占用	
  Drv_SPL06CSPinInit();	
//	//初始化磁力计片选管脚并置高，此时不工作,后续函数中，每次读写完都会置高，从而不占用	
  Drv_AK8975CSPinInit();

//初始化ICM20602,通过读取ID判断是否正确，同时开启其1ms中断输出，开启外部中断，进行1ms中断服务
//相关标志位都放到Ano_FcData.h中
	/*陀螺仪加速度初始化*/	
	Set_ICMstatus(Drv_icm20602Init());
	Set_Braostatus(Drv_Spl0601Init());
	


	
	//滴答时钟初始化
	SysTick_Init(1000);	//1/1000s, 1ms进一次中断,并提供查询任务的时间	
	
	
	
//	Bsp_Key_Init();  //初始化按键PK0,1,上拉输入
	
	/*串口0接数传*/
	Drv_Uart0Init(500000);//,测试通过
//	Drv_Uart0SendBuf("This is Uart0 Test!\r\n",21);

	//Drv_Uart1Init(115200);//此时PB0和PB1此时作为串口,测试通过
	//Drv_Uart1SendBuf("This is Uart1 Test!\r\n",21);
	
	Bsp_ParamterInit();  //EEPROM初始化
	Para_Data_Init();//数据读取	

	Drv_Uart2Init(19200);	//接优像光流

	
	//优像光流初始化
	Set_OF_type((Drv_OFInit()==0)?0:2);
	if(Get_OF_type()==2)//优像光流初始化成功
	{
		//大功率激光初始化
		Drv_Laser_Init();	
	}
	else if(Get_OF_type()==0)//优像光流初始化失败
	{
		Drv_Uart2Init(500000);	//接匿名光流
		Set_OF_type(1);	
	}
	
	//Drv_Uart2SendBuf("This is Uart2 Test!\r\n",21);
	
	//Drv_Uart3Init(115200);////此时PC6和PC7此时作为串口,测试通过
	//Drv_Uart3SendBuf("This is Uart3 Test!\r\n",21);	

	//Drv_Uart4Init(115200);////此时PC4和PC5此时作为串口,测试通过
	//Drv_Uart4SendBuf("This is Uart4 Test!\r\n",21);

	//Drv_Uart5Init(115200);////此时PJ2和PE5此时作为串口,测试通过
	//Drv_Uart5SendBuf("This is Uart5 Test!\r\n",21);


	//Drv_Uart6Init(115200);//用来与上位机通信,测试通过
	//Drv_Uart6SendBuf("This is Uart6 Test!\r\n",21);
	
	PID_Rest();
	

////	
////	//遥控接收模式初始化
////进行PPM或SBUS选择，初始化，其中
///*
//  PPM 进行外部脉宽捕获，进入中断服务函数PPM_Decode();执行PPM_Cal()函数，进行PPM通道数据计算
//得到的摇杆数据分别为RC_PPM.Captures[]和Rc_Sbus_In[]
//在带入pid控制前，还要进行两个步骤，
//一是把取值范围不同的两组数据归一化到同一个范围内，这样在修改接收机模式时不会影响其他参数的选择。
//二是提高数据的可靠性，毕竟是多旋翼飞行器，一但使用了错误的遥控数据，将会发生灾难性的炸鸡，这是不可接受的，
//匿名针对这个问题的解决方案是利用“通道看门狗”		
//*/
//	Remote_Control_Init();	
///*
//在线调试，可以看到PPM的捕获值在1000--2000之间。
//*/


//	//电机输出初始化
	Bsp_Pwm_OutInit();	//8路排针,测试通过
	
	/*PID参数初始化*/
	All_PID_Init();

///*
//八路飞行的PWM，一路加热的PWM。
//400 Hz，//输入0-1000，对应输出1250-2500(1--2ms)
//测试通过*/
/////************************************************/	
//	Bsp_Motor_PWMSet(0,0);	//底板丝印，第0路，对应GPIO_PH7_M0PWM7，输出高脉宽1ms
//	Bsp_Motor_PWMSet(1,100);	//输出高脉宽1.1ms
//	Bsp_Motor_PWMSet(2,200);//输出高脉宽1.2ms	
//	Bsp_Motor_PWMSet(3,300);//输出高脉宽1.3ms
//	Bsp_Motor_PWMSet(4,400);//输出高脉宽1.4ms	
//	Bsp_Motor_PWMSet(5,500);//输出高脉宽1.5ms	
//	Bsp_Motor_PWMSet(6,800);//输出高脉宽1.6ms	
//	Bsp_Motor_PWMSet(7,1000);//输出高脉宽1.7ms
/////************************************************/	

}

void Bsp_Test(void)
{
	//触发ADC采样
//	Drv_Adc0Trigger();  //在线调试，从而可以查看Adc_Voltage 数据
  u8 count1;
	
	if(key_scan() == 1)  //按键按下
	{
		for(count1=0;count1<5;count1++)//底板上LED闪烁
		{
				Drv_LedOnOff(LED_1, LED_ON); delay_ms(100); 
				Drv_LedOnOff(LED_1, LED_OFF);delay_ms(100); 			
//			led_Toggle(LED_R);
		}		
	}	
	if(key_scan() == 2)  //按键按下
	{
		for(count1=0;count1<5;count1++)//底板上LED闪烁
		{
				Drv_LedOnOff(LED_1, LED_ON); delay_ms(200); 
				Drv_LedOnOff(LED_1, LED_OFF);delay_ms(200); 			
//			led_Toggle(LED_R);
		}		
	}	
//  if(key_scan() == 1)  //按键按下灯灭
//	{
//	  Drv_LedOnOff(LED_S, 1);
//		
//	  Drv_MotorPWMSet(4,0);	 //校准电调 1ms
//	  Drv_MotorPWMSet(5,0);	
//	  Drv_MotorPWMSet(6,0);	
//	  Drv_MotorPWMSet(7,0);		
//		
//	  Drv_MotorPWMSet(0,1000);	 //校准电调 1ms
//	  Drv_MotorPWMSet(1,1000);	
//	  Drv_MotorPWMSet(2,1000);	
//	  Drv_MotorPWMSet(3,1000);			
//	}
//	else
//	{
//	  Drv_LedOnOff(LED_S, 0);
//	  Drv_MotorPWMSet(4,1000);	 //校准电调 2ms
//	  Drv_MotorPWMSet(5,1000);	
//	  Drv_MotorPWMSet(6,1000);	
//	  Drv_MotorPWMSet(7,1000);				
//	}
}


