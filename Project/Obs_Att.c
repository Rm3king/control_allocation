#include "DUT_Data.h"
#include "DUT_IMU.h"
#include "DUT_Icm.h"
#include "Drv_icm20602.h"
#include "Motor.h"
#include "Loc_Ctrl.h"
#include "Att_Ctrl.h"
#include<math.h> 
#include "Obs_Att.h"
#include "CalculatePower.h"

//_rolling_flag_st rolling_flag;
//float temp_time0;


//#define Ix  0.010123f
//#define Iy  0.008959f
//#define Iz  0.016981f

extern _output_t_eta Out_T;//三轴转矩

extern float sin_att_rad_rol, sin_att_rad_pit, sin_att_rad_yaw;
extern float cos_att_rad_rol, cos_att_rad_pit, cos_att_rad_yaw;

//无人机姿态 rad	
extern float att_rad_rol;	
extern float att_rad_pit;	
extern float att_rad_yaw;  
//无人机角速度 rad/s
extern float att_rad_vel_rol;		
extern float att_rad_vel_pit;		
extern float att_rad_vel_yaw;  

extern float qian_rol,qian_pit,qian_yaw;

volatile float obs_att_vel_rol;//角速度观测值
volatile float obs_att_vel_pit;
volatile float obs_att_vel_yaw;//

volatile float obs_att_rol;//角度观测值
volatile float obs_att_pit;
volatile float obs_att_yaw;//
volatile float lambda1, lambda2;//
volatile float dot_lambda_1,dot_lambda_2;
volatile float ar_ob;

volatile float Al_rol,Al_pit,Al_yaw;

extern float tau_r,Fr;
extern float lf, ls,lb;

extern float ub_rol,ub_pit,ub_yaw;
//扰动扭矩观测器
void attitude_obs(float t1_dT_s)
{
	
	float Ju_inv11, Ju_inv12, Ju_inv13, Ju_inv21, Ju_inv22, Ju_inv23, Ju_inv31, Ju_inv32, Ju_inv33;
	
	Ju_inv11 = (Ix*(Iy*cos_att_rad_rol*cos_att_rad_rol + sin_att_rad_rol*sin_att_rad_rol*Iz)*sin_att_rad_pit*sin_att_rad_pit/(cos_att_rad_pit*cos_att_rad_pit) + Iz*Iy)/Ix/Iy/Iz;

	Ju_inv12 =-(Iy - Iz)*sin_att_rad_rol*cos_att_rad_rol*sin_att_rad_pit/cos_att_rad_pit/Iy/Iz;

	Ju_inv13 = (Iy*cos_att_rad_rol*cos_att_rad_rol + sin_att_rad_rol*sin_att_rad_rol*Iz)*sin_att_rad_pit/(cos_att_rad_pit*cos_att_rad_pit)/Iy/Iz;

	Ju_inv21 =-(Iy - Iz)*sin_att_rad_rol*cos_att_rad_rol*sin_att_rad_pit/cos_att_rad_pit/Iy/Iz;

	Ju_inv22 = (Iy*sin_att_rad_rol*sin_att_rad_rol + Iz*cos_att_rad_rol*cos_att_rad_rol)/Iy/Iz;

	Ju_inv23 =-(Iy - Iz)*sin_att_rad_rol*cos_att_rad_rol/cos_att_rad_pit/Iy/Iz;

	Ju_inv31 = (Iy*cos_att_rad_rol*cos_att_rad_rol + sin_att_rad_rol*sin_att_rad_rol*Iz)*sin_att_rad_pit/(cos_att_rad_pit*cos_att_rad_pit)/Iy/Iz;

	Ju_inv32 =-(Iy - Iz)*sin_att_rad_rol*cos_att_rad_rol/cos_att_rad_pit/Iy/Iz;

	Ju_inv33 = (Iy*cos_att_rad_rol*cos_att_rad_rol + sin_att_rad_rol*sin_att_rad_rol*Iz)/(cos_att_rad_pit*cos_att_rad_pit)/Iy/Iz;


	obs_T.T_obs_roll  	+= -Para.set.pid_att_1level[ROL][MKI]*(obs_att_vel_rol-att_rad_vel_rol)*t1_dT_s/1000.0f;
	obs_T.T_obs_pitch 	+= -Para.set.pid_att_1level[PIT][MKI]*(obs_att_vel_pit-att_rad_vel_pit)*t1_dT_s/1000.0f;
	obs_T.T_obs_yaw 		+= -Para.set.pid_att_1level[YAW][MKI]*(obs_att_vel_yaw-att_rad_vel_yaw)*t1_dT_s/1000.0f;
	
	
	///  用于调节观测值
	Fr = Fr*1.0f;
	tau_r = tau_r*1.0f;
	
	Al_rol = -lambda2*ls*Fr -lambda1*tau_r;
	Al_pit = lambda2*lf*Fr ;
	Al_yaw = lambda1*ls*Fr -lambda2*tau_r;
	
	obs_att_vel_rol += (- Para.set.pid_att_2level[ROL][MKI]*(obs_att_vel_rol-att_rad_vel_rol) + Ju_inv11*(ub_rol+qian_rol+Al_rol)  + Ju_inv12*(ub_pit+qian_pit+Al_pit)  + Ju_inv13*(ub_yaw +qian_yaw+Al_yaw))*t1_dT_s/1000.0f;//角速度观测值
	obs_att_vel_pit += (- Para.set.pid_att_2level[PIT][MKI]*(obs_att_vel_pit-att_rad_vel_pit) + Ju_inv21*(ub_rol+qian_rol+Al_rol)  + Ju_inv22*(ub_pit+qian_pit+Al_pit)  + Ju_inv23*(ub_yaw +qian_yaw+Al_yaw))*t1_dT_s/1000.0f;
	obs_att_vel_yaw += (- Para.set.pid_att_2level[YAW][MKI]*(obs_att_vel_yaw-att_rad_vel_yaw) + Ju_inv31*(ub_rol+qian_rol+Al_rol)  + Ju_inv32*(ub_pit+qian_pit+Al_pit)  + Ju_inv33*(ub_yaw +qian_yaw+Al_yaw))*t1_dT_s/1000.0f;


  dot_lambda_1 = Para.set.pid_gps_loc_1level[MKP] * (tau_r*(obs_att_vel_rol-att_rad_vel_rol)-(obs_att_vel_yaw-att_rad_vel_yaw)*Fr*ls);
	dot_lambda_2 = Para.set.pid_gps_loc_1level[MKI] * (Fr*(obs_att_vel_rol-att_rad_vel_rol)*ls-Fr*(obs_att_vel_pit-att_rad_vel_pit)*lf + (obs_att_vel_yaw-att_rad_vel_yaw)*tau_r);



if ((lambda1>=1)&&(dot_lambda_1>0))
{
    dot_lambda_1=0;
}
	else if ((lambda1 <= -1)&&(dot_lambda_1<0))
	{   dot_lambda_1=0;
	}
if ((lambda2>=1)&&(dot_lambda_2>0))
{
	dot_lambda_2=0;
}
	else if ((lambda2 <= -1)&&(dot_lambda_2<0))
	{
	dot_lambda_2=0;
	}

	lambda1 += dot_lambda_1*0.002f;
	lambda2 += dot_lambda_2*0.002f;
	
	ar_ob = my_atan((lambda2+1.0f),lambda1)*rad2deg+2.0f;

   
	
	//观测限幅
	if(obs_att_rol > pi/2)	
	{
		obs_att_rol = pi/2;
	}
	else if(obs_att_rol < -pi/2)	  
	{
		obs_att_rol = -pi/2;
	}
	
	if(obs_att_pit > pi/2)	
	{
		obs_att_pit = pi/2;
	}
	else if(obs_att_pit < -pi/2)	  
	{
		obs_att_pit = -pi/2;
	}	
	
}


