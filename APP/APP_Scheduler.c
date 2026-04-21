#include "APP_Scheduler.h"
#include "bsp_test.h"
#include "DUT_Imu.h"
#include "IMU_heating.h"
#include "DUT_LED.h"
#include "DUT_RC.h"
#include "DUT_Icm.h"
#include "Data_Mag.h"
#include "Drv_icm20602.h"
#include "DUT_Sensor_Basic.h"
#include "Alt_Ctrl.h"
#include "Loc_Ctrl.h"
#include "Data_of.h"
#include "APP_Power.h"
#include "APP_FlightCtrl.h"
#include "Motor.h"
#include "Att_Ctrl.h"
#include "APP_OLED.h"
#include "User_control.h"

#include "Obs_Att.h"
#include "Obs_Loc.h"

static u8 Icm_run_1ms_flag;
static u8 Icm_run_2ms_flag;
static u8 Icm_run_6ms_flag;
static u8 Icm_run_11ms_flag;
static u8 Icm_run_20ms_flag;
static u8 Icm_run_50ms_flag;

extern s16 APP_RC_CH[CH_NUM];

void INT_1ms_Task(void)
{
  Icm_run_1ms_flag++;
  Icm_run_2ms_flag++;
  Icm_run_6ms_flag++;
  Icm_run_11ms_flag++;
  Icm_run_20ms_flag++;
  Icm_run_50ms_flag++;	
}

void Loop_1ms_Task(u8 nms_Call)
{
	/*LED灯1ms驱动*/
	LED_1ms_DRV();
	/*传感器原始数据获取*/
	Drv_icm20602_Original_Read(); //读取ICM20602中加速度，陀螺仪的原始值	
	/*IMU数据 计算校准滤波*/
	IMU_Data_Filter(nms_Call);	
	
	motionless_check(nms_Call);//静止检测
	/*传感器方向检测（用于校准时的判断）*/
	ImuOrientationDetect();
	
	/*加速度计校准*/
	AccCalibration();
	/*陀螺仪校准*/
	GyroCalibration();
	/*磁罗盘校准*/
	MagCalibration(nms_Call);

	/*姿态解算*/
	IMU_update(nms_Call*1e-3f,\
	  Get_IMU_Prepare_Dat(ICM_GYR,X),Get_IMU_Prepare_Dat(ICM_GYR,Y),Get_IMU_Prepare_Dat(ICM_GYR,Z),\
	  Get_IMU_Prepare_Dat(ICM_ACC,X),Get_IMU_Prepare_Dat(ICM_ACC,Y),Get_IMU_Prepare_Dat(ICM_ACC,Z)	\
	  );
		
	/*获取世界坐标系的XYZ加速度*/
	WCZ_Acc_Get_Task();
	
	/*飞行状态任务*/
	Flight_State_Task(nms_Call,Get_APP_RC_CH());
	
	/*判断光流激光等外设 是否有效*/
	Judge_OF_Task(nms_Call);
	
	/*数传数据交换*/ 
	ANO_DT_Data_Exchange();
}

void Loop_2ms_Task(u8 nms_Call)
{
	Motor_Ctrl_Task(nms_Call);
	
	/*角度环控制*/
	Attitude_controller(nms_Call,APP_RC_CH);	
	attitude_obs(nms_Call);
}


void Loop_6ms_Task(u8 nms_Call)
{
	calculate_RPY();			/*获取姿态角（ROLL PITCH YAW）*/
//	Att2_Ctrl(nms_Call*1e-3f,Get_APP_RC_CH());
}
void Loop_11ms_Task(u8 nms_Call)
{
	/*高度数据融合*/
	WCZ_Fus_Task(nms_Call);
	
	/*飞行模式设置*/
	Flight_Mode_Set(nms_Call);
	LED_Task2(nms_Call);
	
	RC_APP_task(nms_Call);  //遥控器任务
	
	//倾转旋翼速度环控制
	Velocity_controler(nms_Call);
	location_obs(nms_Call);
	
//	/*高度速度环控制*/
//	Alt1_Ctrl(nms_Call*1e-3f);
//	
//	/*高度环控制*/
//	Alt2_Ctrl(nms_Call*1e-3f);
	
	/*匿名光流检测*/
	AnoOF_Check(nms_Call);

}	
void Loop_20ms_Task(u8 nms_Call)
{
	Baro_Sensor_Get();//气压计数据获取
	Mag_sensor_Get();//磁罗盘数据获取
	
//	OLED_Task(nms_Call);
	
//	Loc1_Ctrl(nms_Call);  //位置速度环控制
	
//	InspectionTask(nms_Call);
}	
void Loop_50ms_Task(u8 nms_Call)
{
	Power_UpdateTask(nms_Call);//电压检测
	Ano_Parame_Write_task(nms_Call); //读写参数

}


void Main_Task(void)
{

	if(Icm_run_1ms_flag>=1)
	{
	  Icm_run_1ms_flag = 0;
		Loop_1ms_Task(1);
//		Loop_Task_0();
	}
	if(Icm_run_2ms_flag>=2)
	{
	  Icm_run_2ms_flag = 0;
		Loop_2ms_Task(2);
	}
	if(Icm_run_6ms_flag>=6)
	{
	  Icm_run_6ms_flag = 0;
		Loop_6ms_Task(6);
//		Loop_Task_2(0);
	}	
	if(Icm_run_11ms_flag>=11)
	{
	  Icm_run_11ms_flag = 0;
		Loop_11ms_Task(11);
	}	
	if(Icm_run_20ms_flag>=20)
	{
	  Icm_run_20ms_flag = 0;
		Loop_20ms_Task(20);
	}
	if(Icm_run_50ms_flag>=50)
	{
	  Icm_run_50ms_flag = 0;
		Loop_50ms_Task(50);
	}
}
