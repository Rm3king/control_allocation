#include "DUT_Data.h"
#include "OnekeyFlightCtrl.h"
#include "DUT_RC.h"
#include "Data_mag.h"
#include "DUT_IMU.h"

u32 TimeStamp = 0,time = 0;            //TimeStamp为目前时间，time为计算时间
static u8 stage = 0,switchflag = 0;     //当前所处飞行阶段

static inline void reset()    //复位时间以及标志位
{
	TimeStamp = 0;
}

//uint8_t cmd_take_off_f;
//void Takeoff()
//{
//	if(Get_Flight_Mode() == LOC_HOLD && (Get_OF_ON()  || Get_GPS_State()))
//	{
//		if(Get_Autotakeoffstatus() == AUTO_TAKE_OFF_NULL)
//		{	
//			if(cmd_take_off_f == 0)
//			{
//				cmd_take_off_f = 1;
//				//发送字符串
//				ANO_DT_SendString("Take off!");
//				//一键起飞
//				one_key_take_off();
//			}
//		}
//	}
//}



//void StageTask0(u32 timestamp)               //遥控器起飞检测
//{
//	if(Get_APP_RC_CH()[AUX3] < 0) 
//	{
//		switchflag = 1;
//	}
//	
//	if(switchflag == 1 && Get_APP_RC_CH()[AUX3] > 0)
//	{
//		ANO_DT_SendString("Stage1: Takeoff Pending");
//		stage = 1;
//		reset();
//		time = 5000;
//	}
//}

//uint8_t emergencyflag = 0;
//void StageTask1(u32 timestamp)               //起飞等待，到达时间则起飞
//{
//	if(timestamp < time)
//		return;
//	else if(timestamp >= time)
//	{
//		Takeoff();
//		ANO_DT_SendString("Stage2: Take off");
//		stage = 2;
//		reset();
//		time = 6000;
//	}
//}


//void InspectionTask(u8 dT_ms)
//{
//	TimeStamp += dT_ms;
//	if(stage == 0)
//		StageTask0(TimeStamp);
//	
//	else if(stage == 1)
//		StageTask1(TimeStamp);
//	
//	
//	if(Get_APP_RC_CH()[AUX1]>0 && Get_APP_RC_CH()[AUX2]>0)
//	{
//		if(Get_MAG_Offset_flag()==1)
//		{
//			Get_IMU_Para()->G_reset = 1;
//		}
//		Set_Lockcmd(1);
//		if(!emergencyflag)
//		{
//			emergencyflag = 1;
//			ANO_DT_SendString("Emergency stop!");
//		}
//	}
//	
//}