#include "DUT_Data.h"
#include "OnekeyFlightCtrl.h"
#include "DUT_Math.h"
#include "Alt_Ctrl.h"

static u16 one_key_taof_start;
///**********************************************************************************************************
//*函 数 名: one_key_take_off
//*功能说明: 一键起飞，调用此即可以达到指定的高度
//*形    参: 无
//*返 回 值: 无
//**********************************************************************************************************/
//void one_key_take_off() //程控的自动起飞需在定点状态下启用
//{
//	if(Get_Unlock_err()==0)     //解锁无报错
//	{
//		if(Get_Autotakeoffstatus() == AUTO_TAKE_OFF_NULL && one_key_taof_start == 0)
//		{
//			Set_autoheight(90);        //一键起飞高度设定
//			one_key_taof_start = 1;
//			Set_Lockcmd(2);       //发出解锁指令
//		}
//	}
//}
///*一键降落*/
//void one_key_land()
//{
//	Set_Autotakeoffstatus(AUTO_LAND); //flag.auto_take_off_land = AUTO_LAND;
//}
///**********************************************************************************************************
//*函 数 名: take_off_delay_task
//*功能说明: 一键起飞延时任务，以及标志位的设定
//*形    参: 调用函数的周期
//*返 回 值: 无
//**********************************************************************************************************/
//static void take_off_delay_task(u16 dt_ms)
//{
//	if(one_key_taof_start != 0)
//	{
//		one_key_taof_start += dt_ms;
//		if(one_key_taof_start > 1400 && Get_Motor_State() == 1)
//		{
//			one_key_taof_start = 0;
//			if(Get_Autotakeoffstatus()==AUTO_TAKE_OFF_NULL)
//			{
//				Set_Autotakeoffstatus(AUTO_TAKE_OFF);
//				Set_Takeoffstatus(1);       //起飞
//			}
//		}
//	}
//	if(Get_LockStatus() == 1)
//	{
//		one_key_taof_start = 0;
//	}
//}
///**********************************************************************************************************
//*函 数 名: Auto_Take_Off_Task
//*功能说明: 计算自动起飞速度并判断是否退出自动起飞
//*形    参: 调用函数的周期
//*返 回 值: 自动起飞速度
//**********************************************************************************************************/
//s16 Auto_Take_Off_Task(u8 dT_ms)
//{
//	static u16 take_off_ok_cnt;
//	static s16 auto_taking_off_speed;
//	take_off_delay_task(dT_ms);
//	
//	if(Get_LockStatus()!=1)        //飞机解锁且起飞标志位置位，将自动起飞设为起飞
//	{
//		if(Get_Takeoffstatus())
//		{	
//			if(Get_Autotakeoffstatus() == AUTO_TAKE_OFF_NULL)
//			{
//				Set_Autotakeoffstatus(AUTO_TAKE_OFF);		
//			}
//		}
//	}
//	else
//	{
//		auto_taking_off_speed = 0;	
//		Set_Autotakeoffstatus(AUTO_TAKE_OFF_NULL);	
//	}
//	
//	if(Get_Autotakeoffstatus() == AUTO_TAKE_OFF)
//	{
//		s16 max_take_off_vel = LIMIT(Para.set.auto_take_off_speed,20,200); //设置最大起飞速度
//		take_off_ok_cnt += dT_ms;
//		auto_taking_off_speed = AUTO_TAKE_OFF_KP *(Para.set.auto_take_off_height-Get_Wcz_Spe_or_Hei(height)->out);
//		auto_taking_off_speed = LIMIT(auto_taking_off_speed,0,max_take_off_vel);  //计算起飞速度
//		if(take_off_ok_cnt>=5000 || (Para.set.auto_take_off_height - Get_Alt2_Data()->expect) < 2)    //退出起飞流程条件，达到指定时间或达到预定高度
//		{
//			Set_Autotakeoffstatus(AUTO_TAKE_OFF_FINISH);
//			//发送字符串
//			ANO_DT_SendString("Take off OK!");
//		}
//	}
//	else 
//	{
//		take_off_ok_cnt = 0;
//		if(Get_Autotakeoffstatus() ==AUTO_TAKE_OFF_FINISH)
//		{
//			auto_taking_off_speed = 0;                //自动起飞结束将自动起飞速度置0
//		}
//	}
//	if(Get_Autotakeoffstatus() == AUTO_LAND)
//	{
//		//设置自动下降速度
//		auto_taking_off_speed = -(s16)LIMIT(Para.set.auto_landing_speed,20,200);
//	}
//	return auto_taking_off_speed;
//}
