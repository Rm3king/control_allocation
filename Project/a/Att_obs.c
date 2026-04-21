
#include "Drv_icm20602.h"
#include "Drv_spl06.h"
#include "Ano_MotionCal.h"

#include "Ano_MotorCtrl.h"
#include "Ano_FlyCtrl.h"

#include "Ano_ProgramCtrl_User.h"
#include<math.h> 

#include "DUT_Data.h"
#include "DUT_IMU.h"
#include "DUT_Icm.h"
#include "Drv_icm20602.h"
#include "Motor.h"
#include "Att_Ctrl.h"
#include "Att_obs.h"



//_rolling_flag_st rolling_flag;
//float temp_time0;


#define Ix  0.010123f
#define Iy  0.008959f
#define Iz  0.016981f


float K_rol = 5.0f;
float K_pit = 5.0f;
float K_yaw = 5.0f;


float L1_rol ;
float L2_rol ;
float L3_rol ;

float L1_pit ;
float L2_pit ;
float L3_pit ;

float L1_yaw ;
float L2_yaw ;
float L3_yaw ;




//#define pi  3.1415926f
#define deg2rad  0.0174233f
#define rad2deg  57.29578f

//姿态控制处理
//_input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算
_obs_t obs_T;//输出三轴转矩





volatile float obs_rol;//角度观测值
volatile float obs_pit;
volatile float obs_yaw;//

volatile float err_obs_rol;//角度观测误差
volatile float err_obs_pit;
volatile float err_obs_yaw;//

volatile float obs_rol_speed;//角速度观测值
volatile float obs_pit_speed;
volatile float obs_yaw_speed;//

volatile float obs_rol_acc;//由扰动引起的加速度观测值
volatile float obs_pit_acc;
volatile float obs_yaw_acc;//

volatile float obs_rol_t;//由扰动引起的加速度观测值
volatile float obs_pit_t;
volatile float obs_yaw_t;//



//姿态控制器
void attitude_obs(float t1_dT_s)
{
//	temp_time0 = dT_s;

	//期望俯仰角，直接给

	
	/*
	att_rol = imu_data.rol;//单位度
	att_pit = imu_data.pit;
	att_yaw = imu_data.yaw;
	*/
	
	/*
	att_rol_speed =  sensor.Gyro_deg[X];//
	att_pit_speed = -sensor.Gyro_deg[Y];//
	att_yaw_speed = -sensor.Gyro_deg[Z];//
	*/
	err_obs_rol = -obs_rol+att_rol;//角度误差
	err_obs_pit = -obs_pit+att_pit;//
	err_obs_yaw = -obs_yaw+att_yaw;//	
	/*
	if(err_yaw > 180)
		err_yaw = err_yaw - 360;
	else if(err_yaw < -180)
		err_yaw = err_yaw + 360;
	
	*/
	
//	if (err_obs_rol ==0)
//		err_obs_rol=0.000001f;

	L1_rol = 3.0f * K_rol;
	L2_rol = 3.0f * K_rol* K_rol;
  L3_rol = K_rol* K_rol* K_rol;
	
  L1_pit = 3.0f * K_pit;
	L2_pit = 3.0f * K_pit* K_pit;
  L3_pit = K_pit* K_pit* K_pit;
	
  L1_yaw = 3.0f * K_yaw;
	L2_yaw = 3.0f * K_yaw* K_yaw;
  L3_yaw = K_yaw* K_yaw* K_yaw;

	obs_rol       += (obs_rol_speed + L1_rol * (err_obs_rol/fabs(err_obs_rol)) *powf(fabs(err_obs_rol),0.8947f))*0.002f;
	obs_rol_speed += (obs_rol_acc + Out_T.T_roll/Ix/deg2rad +L2_rol* (err_obs_rol/fabs(err_obs_rol))*powf(fabs(err_obs_rol),0.7895f))*0.002f;
	obs_rol_acc   += (L3_rol* (err_obs_rol/fabs(err_obs_rol))*powf(fabs(err_obs_rol),0.6841f))*0.002f;
	
	obs_pit       += (obs_pit_speed + L1_pit * (err_obs_pit/fabs(err_obs_pit)) *powf(fabs(err_obs_pit),0.8947f))*0.002f;
	obs_pit_speed += (obs_pit_acc + Out_T.T_pitch/Iy/deg2rad +L2_pit* (err_obs_pit/fabs(err_obs_pit))*powf(fabs(err_obs_pit),0.7895f))*0.002f;
	obs_pit_acc   += (L3_pit* (err_obs_pit/fabs(err_obs_pit))*powf(fabs(err_obs_pit),0.6841f))*0.002f;
	
	obs_yaw       += (obs_yaw_speed + L1_yaw * (err_obs_yaw/fabs(err_obs_yaw)) *powf(fabs(err_obs_yaw),0.8947f))*0.002f;
	obs_yaw_speed += (obs_yaw_acc + Out_T.T_yaw/Iz/deg2rad +L2_yaw* (err_obs_yaw/fabs(err_obs_yaw))*powf(fabs(err_obs_yaw),0.7895f))*0.002f;
	obs_yaw_acc   += (L3_yaw* (err_obs_yaw/fabs(err_obs_yaw))*powf(fabs(err_obs_yaw),0.6841f))*0.002f;
	
	
	//观测值限幅
	if(obs_rol > 45.0f)		      obs_rol = 45.0f;
	else if(err_yaw < -45.0f)		obs_rol = -45.0f;
	
	if(obs_pit > 45.0f)		      obs_pit = 45.0f;
	else if(obs_pit < -45.0f)		obs_pit = -45.0f;
	
	
	
	
	obs_T.T_obs_roll  = obs_rol * Ix * deg2rad;
	obs_T.T_obs_pitch = obs_pit * Iy * deg2rad;
	obs_T.T_obs_yaw   = obs_yaw * Iz * deg2rad;
/*
	err_rol_speed = 0.0f - att_rol_speed;//角速度误差
	err_pit_speed = 0.0f - att_pit_speed;//角速度误差
	err_yaw_speed = 0.0f - att_yaw_speed;//角速度误差
*/


	
}


