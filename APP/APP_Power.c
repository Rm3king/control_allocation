#include "APP_Power.h"
#include "DUT_Data.h"
#include "DUT_Filter.h"
#include "Bsp_led.h"
#include "DUT_Math.h"
#include "Bsp_Adc.h"
#include "DUT_LED.h"


float Plane_Votage = 0;
static float voltage_f = 30000;
static u8 voltage_init_ok;
void Power_UpdateTask(u8 dT_ms)
{
	static s16 voltage_s16;
	float cut_off_freq;
	//触发ADC采样
	Bsp_Adc0_Trigger();
	//赋值电压数据
	voltage_s16 = Get_Voltage()*1000;//扩大1000倍 方便滤波
	
	if(voltage_init_ok == 0)
	{
		cut_off_freq = 2.0f;
		
		if(voltage_f >2000 && ABS(voltage_s16 - voltage_f) <200)
		{
			voltage_init_ok = 1;
		}
	}	
	else
	{
		cut_off_freq = 0.02f;
	}
	
	LPF_1_(cut_off_freq,dT_ms*1e-3f,voltage_s16,voltage_f);//低通滤波器（LPF）
	

	
	Plane_Votage = voltage_f *0.001f;//飞行器电池 电压
//	Plane_Votage = 15;


		
	if(Plane_Votage<Para.set.lowest_power_voltage)//电池电压小于设定的最低电压值
	{
		Set_PowerState(3);//flag.power_state = 3;//将禁止解锁		
	}
	else
	{
		Set_PowerState(1);//flag.power_state = 1;//允许解锁	
	}

	if(Plane_Votage<Para.set.warn_power_voltage)//电池电压小于设定的低电压警报值
	{
		
		LED_STA.lowVt = 1;//低电压状态标志
	}
	else if(Plane_Votage>Para.set.warn_power_voltage+0.2f)//+0.2为了避免测量误差
	{
		LED_STA.lowVt = 0;
	}
		
	if(Plane_Votage<Para.set.return_home_power_voltage)//返航电压
	{
		
	
	}
}
/*获取Plane_Votage*/
float Get_Plane_Votage(void)
{
	return Plane_Votage;
}