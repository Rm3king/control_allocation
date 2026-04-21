#include "DUT_LED.h"
#include "DUT_Data.h"




u16 led_accuracy = 20;//该时间应与LED_Duty()调用周期相同
float LED_Brightness[4] = {0,0,0,0}; //新版飞控只有一个LED灯


/*
通过1ms中断 定时扫描各led状态，从而进行led的1ms开关。
另外一个LED_Task2函数来决定不同状态的显示。通过LED_Brightness[4]数组来分时控制LED的亮灭。
3个控制函数：分别是
// 用来控制 哪个LED 亮灭
static void ledOnOff(u8 led)
//设置LED呼吸灯时间
static void ledBreath(u8 dT_ms,u8 led,u16 T)
//					调用周期   LED     亮时间    灭时间
static void ledFlash(u8 dT_ms,u8 led, u16 on_ms,u16 off_ms)  */

//LED的1ms驱动，在1ms定时中断里调用
void LED_1ms_DRV( ) //0~20
{
	static u16 led_cnt[4];
	u8 i;
	for(i=0;i<4;i++)
	{
		if( led_cnt[i] < LED_Brightness[i] )
		{
			switch(i)
			{
				case 0:	
					Drv_LedOnOff(LED_1, 1);//LED1_ON;
				break;
			}
		}
		else
		{
			switch(i)
			{
				case 0:	
					Drv_LedOnOff(LED_1, 0);//LED1_OFF;
				break;
			}
		}
		
		if(++led_cnt[i]>=led_accuracy)
		{
			led_cnt[i] = 0;
		}
	}
	

}

static void ledOnOff(u8 led)
{
	for(u8 i=0; i<LED_NUM; i++)
	{
		if(led & (1<<i))
			LED_Brightness[i] = 20;
		else
			LED_Brightness[i] = 0;
	}
}

//设置LED呼吸灯时间
static void ledBreath(u8 dT_ms,u8 led,u16 T)
{
	static u8 dir[LED_NUM];
	
	for(u8 i=0; i<LED_NUM; i++)
	{
		if(led & (1<<i))
		{
			switch(dir[i])
			{
				case 0:
					LED_Brightness[i] += safe_div(led_accuracy,((float)T/(dT_ms)),0);
					if(LED_Brightness[i]>20)
					{
						dir[i] = 1;
					}
				
				break;
				case 1:
					LED_Brightness[i] -= safe_div(led_accuracy,((float)T/(dT_ms)),0);
					if(LED_Brightness[i]<0)
					{
						dir[i] = 0;
					}
					
				break;
					
				default:
					dir[i] = 0;
				break;
			}
		}
		else
			LED_Brightness[i] = 0;
	}
}
//					调用周期   LED     亮时间    灭时间
static void ledFlash(u8 dT_ms,u8 led, u16 on_ms,u16 off_ms)
{
	static u16 tim_tmp;
	
	if(tim_tmp < on_ms)
		ledOnOff(led);
	else
		ledOnOff(0);
	
	tim_tmp += dT_ms;    //调用时间累加
	if(tim_tmp >= (on_ms + off_ms))    //调用时间累加 大于亮+灭周期
		tim_tmp = 0;
}

void SetLED_noRC(u8 number)
{
	LED_STA.noRc = number;
}

void SetLED_calAcc(u8 number)
{
	LED_STA.calAcc = number;
}
void SetLED_calGyr(u8 number)
{
	LED_STA.calGyr = number;
}
void SetLED_calMag(u8 number)
{
	LED_STA.calMag = number;
}

void SetLED_rst_imu(u8 number)
{
	LED_STA.rst_imu = number;
}
void SetLED_lowVt(u8 number)
{
		LED_STA.lowVt = number;
}
void SetLED_errOneTime(u8 number)
{
	LED_STA.errOneTime = number;
}
void SetLED_errMpu(u8 number)
{
	LED_STA.errMpu = number;
}
void SetLED_errMag(u8 number)
{
		LED_STA.errMag = number;
}
void SetLED_errBaro(u8 number)
{
		LED_STA.errBaro = number;
}

_led_sta LED_STA;
void LED_Task2(u8 dT_ms)  //11ms执行一次，用来实现LED的各类效果
{
	static u16 timtmp = 0;
	timtmp += dT_ms;
	
	
	if(LED_STA.lowVt)
		LED_Brightness[0] = 20;    //电量低关闭LED
	else if(Get_OF_ON())
		ledFlash(dT_ms,LED_1,100,100);  //光流正常闪烁
	else
		LED_Brightness[0] = 0;    //其它情况开启LED

	
	
//	if((timtmp > 0) && (timtmp <= 1000) )  ///显示传感器校准状态
//	{
//		if(LED_STA.calAcc || LED_STA.calGyr || LED_STA.rst_imu)//陀螺仪，加速度，白色，慢闪
//		{
//			ledFlash(dT_ms,LED_1,40,40);
//		}	
//	}
//	if((timtmp > 1000) && (timtmp <= 2000) ) 
//	{
//		if(LED_STA.heating)//LED_STA.errOneTime
//	  {
//      ledBreath(dT_ms,LED_1,200);
//			//LED_STA.heating =0;
//		}
//	}
//	if((timtmp > 2000) && (timtmp <= 3000) ) 
//	{
//      ledBreath(dT_ms,LED_1,200);
//	}	
//	
//	if(timtmp > 3000) timtmp = 0; //timtmp的时间为总的指示时间之和
}

/*
开机静止前	白色快闪	开机后默认状态，飞机正常初始化完毕，并静止后（尽量水平，但不必须），进入正常状态
正常运行提示	短闪+长间隔	飞控正常运行，灯光提示为模式提示+模块提示+长间隔
未解锁状态：模式提示为白色短闪，闪烁次数1-3，分别代表飞行模式1、2、3，分别为自稳，定点，返航
解锁状态：模式提示为绿色短闪，闪烁次数1-3，分别代表飞行模式1、2、3
GPS模块定位正常：模块提示为蓝色单闪
光流模块工作正常：模块提示为紫色单闪
示例：白-白-蓝-长间隔：表示模式2，未解锁，GPS定位正常
绿-绿-紫-长间隔：表示模式2，光流正常
罗盘校准步骤1	黄色快闪	罗盘校准第一步提示，请将飞机放平，自动进入步骤2
罗盘校准步骤2	绿色呼吸	水平旋转提示，绿色呼吸期间，飞机水平端在胸前，人原地顺时针转360度，若过程出错，比如水平倾斜太大，会返回步骤1
罗盘校准步骤3	紫色快闪	水平旋转完成标志，此时将飞机机头朝向天空，自动进入步骤4
罗盘校准步骤4	蓝色呼吸	直旋转提示，蓝色呼吸期间，飞机机头朝上端在胸前，人原地逆时针转360度，若过程出错，比如没有保持机身垂直，会返回步骤3
罗盘校准完毕	红色/绿色	常亮2秒，红色表示校准失败，绿色标识校准成功
数据保存中	绿色	在数据存储过程中，绿色常亮
传感器故障	红色短闪+长间隔	20602：快闪2次，8975：快闪3次，spl06：快闪4次
低压报警	红色短闪+短间隔	高频红色闪烁，表示电压低于报警电压
失控	红色呼吸	遥控接收机异常，飞机进入失控状态


*/
