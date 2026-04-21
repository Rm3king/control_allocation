#include "PID.h"
#include "DUT_Data.h"
#include "DUT_IMU.h"
#include "DUT_Icm.h"
#include "Drv_icm20602.h"
#include "Motor.h"
#include "Loc_Ctrl.h"
#include "Att_Ctrl.h"
#include "Obs_Att.h"
#include "CalculatePower.h"

//姿态控制处理
_input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算
_output_t_eta Out_T;//输出三轴转矩Euler
_output_t_b  Out_T_b;//输出三轴转矩body

extern _imu_st imu_data;
extern _obs_t obs_T;//输入三轴扰动扭矩估计

//static s32 max_yaw_speed;

float cff = 0.0170813f; //共轴电机反扭系数
float lsf = 0.285f; //共轴电机安装位置y方向

volatile float Vx;//速度
volatile float Vy;//速度
volatile float Vz;//

//位置控制，处理速度环，原高度环控制也放在这里,直接变量定义
float a_for = 0.5f;//微分先行
float a_lpf = 0.5f;//角速度低通滤波

float att_KP=60.0f;  //10    	角速度p   roll 60		pit 65
float att_KI=6.8f;   //5			角度p     roll 6.8	pit 6.2
float att_KD=3.0f;   //0.35   角速度d  	最终p att_KI*att_KP 最终d att_KP

float att_yaw_KP=6.0f; 	//6.0
float att_yaw_KI=4.0f; 	//角度p 4.0
float att_yaw_KD=0.15; 	//0.15    

float sin_att_rad_rol, sin_att_rad_pit, sin_att_rad_yaw;
float cos_att_rad_rol, cos_att_rad_pit, cos_att_rad_yaw;

//设定期望偏航角速度
float set_att_rad_vel_yaw; 

/*无人机期望角速度 rad*/
float desired_att_rad_vel_rol;		
float desired_att_rad_vel_pit;	
float desired_att_rad_vel_yaw;	

float desired_att_rad_yaw_old;
float att_rad_yaw_old;


//无人机姿态角期望记录值
float roll_d_old;


//无人机姿态角误差记录值
float err_att_rad_rol_old;
float err_att_rad_pit_old;
float err_att_rad_yaw_old;

float filtered_deriv_roll;
float filtered_deriv_pit;
float filtered_deriv_yaw;



//无人机角速度 rad 记录值
float att_rad_vel_rol_old;		
float att_rad_vel_pit_old;		
float att_rad_vel_yaw_old;  	
//无人机微分项 惯性环节 rad 
float u_att_rad_vel_rol_old;		
float u_att_rad_vel_pit_old;		
float u_att_rad_vel_yaw_old;

float desired_att_rad_vel_rol_old;
float desired_att_rad_vel_pit_old;
float desired_att_rad_vel_yaw_old;

float err_att_rad_vel_rol;//角速度误差单位rad
float err_att_rad_vel_pit;
float err_att_rad_vel_yaw;

float err_att_rad_rol;//角度误差单位rad
float err_att_rad_pit;
float err_att_rad_yaw;

float err_att_rad_rol_vel_i;
float err_att_rad_pit_vel_i;
float err_att_rad_yaw_vel_i;	

float err_att_rad_rol_i;
float err_att_rad_pit_i;
float err_att_rad_yaw_i;


//无人机姿态 rad	
volatile float att_rad_rol;	
volatile float att_rad_pit;	
volatile float att_rad_yaw;  
//无人机角速度 rad
volatile float att_rad_vel_rol;		
volatile float att_rad_vel_pit;		
volatile float att_rad_vel_yaw;  

float a_rol;
float a_pit;
float a_yaw;

float Jq11, Jq12, Jq13, Jq21, Jq22, Jq23, Jq31, Jq32, Jq33;

volatile float err_rol_int;//角度误差积分
volatile float err_pit_int;
volatile float err_yaw_int;//

volatile float tau_d_rol;//
volatile float tau_d_pit;
volatile float tau_d_yaw;//

volatile float ref_rol;//

volatile float adp_dis_rol;//
volatile float adp_dis_pit;
volatile float adp_dis_yaw;//


volatile float delta_rol_4;
volatile float delta_rol_2;
volatile float com_rol;

volatile float delta_pit_4;
volatile float delta_pit_2;
volatile float com_pit;

volatile float delta_yaw_4;
volatile float delta_yaw_2;
volatile float com_yaw;

volatile float qian_pit, qian_rol, qian_yaw;

extern float F1; //电机1推力
extern float F2; //电机2推力
extern float F3; //电机3推力
extern float F4; //电机4推力
extern float F5; //电机5推力

extern float alpha_r; //右倾转角度		
extern float alpha_l; //左倾转角度	
volatile float kh;
extern float Health_Fac;

//姿态控制处理
//_input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算
//_output_t Out_T;//输出三轴转矩

//float expect_yaw_speed;//期望偏航角速度
//static s32 max_yaw_speed;
	

//姿态控制器
void Attitude_controller(float dT_s,s16 *CH_N)
{
//	temp_time0 = dT_s;

//	In_Att.roll_d = (my_deadzone(CH_N[CH_ROL],0,50) /10);//450转换到45度//姿态调试
//	F_out.Fx_b = (float)CH_N[CH_PIT]/100;//正负5N //姿态调试
//	F_out.Fz_b = -(float)CH_N[CH_THR]/100-10;//-5N到-15N//姿态调试
  //期望偏航角速度 = 遥控器获得期望角速度 + 程控期望角速度 + 地面站期望角速度
	

	/*反馈角度*/
	att_rad_rol = imu_data.rol*deg2rad;//rad
	att_rad_pit = imu_data.pit*deg2rad;
	att_rad_yaw = imu_data.yaw*deg2rad;
	
	att_rad_vel_rol =  Get_IMU_Prepare_Dat(IMU_Gyr_DEG,X)*deg2rad; // sensor.Gyro_deg[X];//
	att_rad_vel_pit = -Get_IMU_Prepare_Dat(IMU_Gyr_DEG,Y)*deg2rad; //sensor.Gyro_deg[Y];//
	att_rad_vel_yaw = -Get_IMU_Prepare_Dat(IMU_Gyr_DEG,Z)*deg2rad; //sensor.Gyro_deg[Z];//
	
	/*正余弦函数*/
	sin_att_rad_rol = my_sin(att_rad_rol);
	sin_att_rad_pit = my_sin(att_rad_pit);
	sin_att_rad_yaw = my_sin(att_rad_yaw);
	//sin_att_rad_yaw = 0.0f;
	cos_att_rad_rol = my_cos(att_rad_rol);
	cos_att_rad_pit = my_cos(att_rad_pit);
	cos_att_rad_yaw = my_cos(att_rad_yaw);
	//cos_att_rad_yaw = 1.0f;

/*****************************************************************************/
	Jq11 = Ix;
	Jq12 = 0;
	Jq13 = -Ix*sin_att_rad_pit;
				 
	Jq21 = 0;
	Jq22 = Iy*cos_att_rad_rol*cos_att_rad_rol + Iz*sin_att_rad_rol*sin_att_rad_rol;
	Jq23 = (Iy - Iz)*cos_att_rad_rol*sin_att_rad_rol*cos_att_rad_pit;

	Jq31 = -Ix*sin_att_rad_pit;  
	Jq32 = (Iy - Iz)*cos_att_rad_rol*sin_att_rad_rol*cos_att_rad_pit;
	Jq33 = Ix*sin_att_rad_pit*sin_att_rad_pit+Iy*sin_att_rad_rol*sin_att_rad_rol*cos_att_rad_pit*cos_att_rad_pit+Iz*cos_att_rad_rol*cos_att_rad_rol*cos_att_rad_pit*cos_att_rad_pit;
/*****************************************************************************/

//期望偏航角速度，累计
	set_att_rad_vel_yaw = my_deadzone(CH_N[CH_YAW],0,50)/450.0f*60.0f*deg2rad;//45度每秒 2ms 500Hz
	
		if(Get_Motor_State() == 1)//正在飞行中
	{
		In_Att.yaw_d += set_att_rad_vel_yaw*dT_s/1000.0f;
	}
	else
	{
		In_Att.yaw_d = att_rad_yaw;
	}
	
	/*限制为+-180度*/
	if(In_Att.yaw_d<-pi) In_Att.yaw_d += 2*pi;
	else if(In_Att.yaw_d>pi) In_Att.yaw_d -= 2*pi;	
	
	err_att_rad_yaw = In_Att.yaw_d-att_rad_yaw; //	 角度误差
	
	if(err_att_rad_yaw > pi)        err_att_rad_yaw -= 2*pi;
	else if(err_att_rad_yaw < -pi)  err_att_rad_yaw += 2*pi;	
	
	/*限制误差增大*/
	if(err_att_rad_yaw>pi/4)
	{
		if(set_att_rad_vel_yaw > 0)
		{
			set_att_rad_vel_yaw = 0;
		}
	}
	else if(err_att_rad_yaw<-pi/4)
	{
		if(set_att_rad_vel_yaw < 0)
		{
			set_att_rad_vel_yaw = 0;
		}
	}	

	/*姿态误差 地面台架1/2*/
//	err_att_rad_rol =  CH_N[CH_ROL]/500.0f*30.0f*deg2rad-att_rad_rol;				//角度误差 CH_N[CH_PIT]±500  *pi/6.0f*rad2deg期望 +-30-att_rad_rol
//	err_att_rad_pit = -CH_N[CH_PIT]/500.0f*30.0f*deg2rad-att_rad_pit;				//角度误差 	期望 +-30-att_rad_pit
//	err_att_rad_yaw = 0.0f; //	 角度误差
//  err_att_rad_yaw = In_Att.yaw_d-att_rad_yaw; //	 角度误差
//	err_att_rad_yaw = my_deadzone(CH_N[CH_YAW],0,50)*pi/(180.0f*7.5f)-att_rad_yaw;	//角度误差  期望 +-30
/*姿态误差 实际飞行2/2*/
//	err_att_rad_rol = In_Att.roll_d-att_rad_rol; //  角度误差
//	err_att_rad_pit = In_Att.pitch_d-att_rad_pit; //  角度误差
//	err_att_rad_yaw = In_Att.yaw_d-att_rad_yaw; //	 角度误差
//	err_att_rad_rol =  CH_N[CH_ROL]/500.0f*30.0f*deg2rad-att_rad_rol;				//角度误差 CH_N[CH_PIT]±500  *pi/6.0f*rad2deg期望 +-30-att_rad_rol
//	err_att_rad_pit = -CH_N[CH_PIT]/500.0f*30.0f*deg2rad-att_rad_pit;				//角度误差 	期望 +-30-att_rad_pit
//	err_att_rad_yaw = 0.0f; //	 角度误差
	
/*期望姿态 地面台架1/2 +注释 Loc_Ctrl.c里面的内容 */

/*期望姿态 实际飞行2/2 取消注释 Loc_Ctrl.c里面的内容 */	
	
//	if(CH_N[CH_ROL]/500.0f*10.0f*deg2rad>=5.0f*deg2rad)
//		In_Att.roll_d  = 10.0f*deg2rad;
//	else if((CH_N[CH_ROL]/500.0f*10.0f*deg2rad<=-5.0f*deg2rad))
//		In_Att.roll_d  = -10.0f*deg2rad;
//	else
//		In_Att.roll_d  = 0.0f;
//	//In_Att.roll_d 	= 	CH_N[CH_ROL]/500.0f*10.0f*deg2rad;
//	
//	In_Att.pitch_d 	=  -CH_N[CH_PIT]/500.0f*10.0f*deg2rad;
//	if(In_Att.pitch_d<0.0f*deg2rad)
//		In_Att.pitch_d  = 0.0f*deg2rad;
//	if(In_Att.pitch_d>0.0f*deg2rad&&In_Att.pitch_d<=5.0f*deg2rad)
//		In_Att.pitch_d  = 0.0f*deg2rad;
//	if(In_Att.pitch_d>=5.0f*deg2rad)
//		In_Att.pitch_d  = 10.0f*deg2rad;
	
	
	//In_Att.pitch_d = (my_deadzone(CH_N[AUX2],0,50) /30.0f);//450转换到30度//
	In_Att.pitch_d 	= 	0.0f;
//	In_Att.roll_d = 1.0f*((CH_N[AUX2]+500.0f)/100.0f)*deg2rad;//1000转换到20度
	
	err_att_rad_rol = In_Att.roll_d-att_rad_rol; //  角度误差
	err_att_rad_pit = In_Att.pitch_d-att_rad_pit; //  角度误差

	
	if(err_att_rad_rol > pi/2)       err_att_rad_rol =  pi/2;
	else if(err_att_rad_rol < -pi/2) err_att_rad_rol = -pi/2;	
	
	if(err_att_rad_pit > pi/2)       err_att_rad_pit =  pi/2;
	else if(err_att_rad_pit < -pi/2) err_att_rad_pit = -pi/2;	
	


	/*期望角速度*/
/*****************************************************************************/
//	desired_att_rad_vel_rol = Para.set.pid_att_2level[ROL][MKP] *	err_att_rad_rol;//期望角速度 单位rad


	filtered_deriv_roll = 0.8 * filtered_deriv_roll + 0.2 * (err_att_rad_rol - err_att_rad_rol_old) /  dT_s * 1000.0f;
	filtered_deriv_pit = 0.8 * filtered_deriv_pit + 0.2 * (err_att_rad_pit - err_att_rad_pit_old) /  dT_s * 1000.0f;
	filtered_deriv_yaw = 0.8 * filtered_deriv_yaw + 0.2 * (err_att_rad_yaw - err_att_rad_yaw_old) /  dT_s * 1000.0f;
	
	desired_att_rad_vel_rol = Para.set.pid_att_2level[ROL][MKP] * err_att_rad_rol +  Para.set.pid_att_2level[ROL][MKD] * filtered_deriv_roll;
	desired_att_rad_vel_pit = Para.set.pid_att_2level[PIT][MKP] *	err_att_rad_pit +  Para.set.pid_att_2level[PIT][MKD] * filtered_deriv_pit;
	//desired_att_rad_vel_yaw = Para.set.pid_att_2level[YAW][MKP] *	err_att_rad_yaw + (0.5f*(In_Att.yaw_d-desired_att_rad_yaw_old)-0.5f*(att_rad_yaw-att_rad_yaw_old))/(dT_s/1000.0f);
	desired_att_rad_vel_yaw = Para.set.pid_att_2level[YAW][MKP] *	err_att_rad_yaw +  Para.set.pid_att_2level[YAW][MKD] * filtered_deriv_yaw;

	
	desired_att_rad_yaw_old = In_Att.yaw_d;
	

	err_att_rad_rol_old = err_att_rad_rol;
	err_att_rad_pit_old = err_att_rad_pit;
	err_att_rad_yaw_old = err_att_rad_yaw;
	
	att_rad_yaw_old = att_rad_yaw;
	
	
	/*角速度误差*/
	err_att_rad_vel_rol = desired_att_rad_vel_rol - att_rad_vel_rol;
	err_att_rad_vel_pit = desired_att_rad_vel_pit - att_rad_vel_pit;
	err_att_rad_vel_yaw = desired_att_rad_vel_yaw - att_rad_vel_yaw;	
//	
/*****************************************************************************/
/*角度误差积分1/2*/
//	err_att_rad_rol_i +=  LIMIT(err_att_rad_rol,-10*0.01745f,10*0.01745f)*0.002f;
//	err_att_rad_pit_i +=  LIMIT(err_att_rad_pit,-10*0.01745f,10*0.01745f)*0.002f;
//	err_att_rad_yaw_i += 0.5f *LIMIT(err_att_rad_yaw,-10*0.01745f,10*0.01745f)*0.002f;

  err_att_rad_rol_i +=  err_att_rad_rol*0.002f;
	err_att_rad_pit_i +=  err_att_rad_pit*0.002f;
	err_att_rad_yaw_i +=  err_att_rad_yaw*0.002f;
	
//	
	err_att_rad_rol_i = LIMIT(err_att_rad_rol_i,-0.5,0.5);
	err_att_rad_pit_i = LIMIT(err_att_rad_pit_i,-0.5,0.5);	
	err_att_rad_yaw_i = LIMIT(err_att_rad_yaw_i,-0.5,0.5);	
/*****************************************************************************/
/*角度误差积分2/2*/
//	err_att_rad_rol_i = 0;
//	err_att_rad_pit_i = 0;	
//	err_att_rad_yaw_i = 0;	
/*****************************************************************************/

/*****************************************************************************/
/*角速度误差积分1/2*/	
	err_att_rad_rol_vel_i +=  LIMIT(err_att_rad_vel_rol,-10*0.01745f,10*0.01745f)*0.002f;
	err_att_rad_pit_vel_i +=  LIMIT(err_att_rad_vel_pit,-10*0.01745f,10*0.01745f)*0.002f;
	err_att_rad_yaw_vel_i +=  LIMIT(err_att_rad_vel_yaw,-10*0.01745f,10*0.01745f)*0.002f;


	err_att_rad_rol_vel_i = LIMIT(err_att_rad_rol_vel_i,-0.5,0.5);
	err_att_rad_pit_vel_i = LIMIT(err_att_rad_pit_vel_i,-0.5,0.5);	
	err_att_rad_yaw_vel_i = LIMIT(err_att_rad_yaw_vel_i,-0.5,0.5);	

/*****************************************************************************/
/*角速度误差积分2/2*/
//	err_att_rad_rol_vel_i = 0.0f;
//	err_att_rad_pit_vel_i = 0.0f;
/*****************************************************************************/

//积分
	if(CH_N[AUX1]>200) 
	{
	tau_d_rol = obs_T.T_obs_roll;//观测器启动	
	tau_d_pit = obs_T.T_obs_pitch;
	tau_d_yaw = obs_T.T_obs_yaw;
	}
	else//观测器关闭
	{
		
	obs_T.T_obs_roll 	= 0.0f;
	obs_T.T_obs_pitch 	= 0.0f;
	obs_T.T_obs_yaw 		= 0.0f;	
		
	tau_d_rol = obs_T.T_obs_roll;
	tau_d_pit = obs_T.T_obs_pitch;
	tau_d_yaw = obs_T.T_obs_yaw;
		
	err_att_rad_rol_i = 0.0f;
	err_att_rad_pit_i = 0.0f;
	err_att_rad_yaw_i = 0.0f;
		
	err_att_rad_rol_vel_i = 0.0f;
	err_att_rad_pit_vel_i = 0.0f;
	err_att_rad_yaw_vel_i = 0.0f;
		
	}

	/*内环角速度控制 1/2 微分先行*/
//	pid_val->exp_d = (expect - pid_val->exp_old) *hz;//期望微分
//	pid_val->fb_d = (feedback - pid_val->feedback_old) *hz;//选这个
//	differential = (pid_arg->kd_ex *pid_val->exp_d - pid_arg->kd_fb *pid_val->fb_d);//微分先行得到的微分项，期望与反馈的微分系数不同
	a_rol =  Para.set.pid_att_1level[ROL][MKP] 		* 	err_att_rad_vel_rol	+ Para.set.pid_att_1level[ROL][MKI] * err_att_rad_rol_vel_i +	Para.set.pid_att_1level[ROL][MKD]		*	(	-(att_rad_vel_rol - att_rad_vel_rol_old))/dT_s*1000.0f;//2ms 500Hz
	a_pit =  Para.set.pid_att_1level[PIT][MKP]		*  	err_att_rad_vel_pit	+ Para.set.pid_att_1level[PIT][MKI] * err_att_rad_pit_vel_i +	Para.set.pid_att_1level[PIT][MKD]		*	(	-(att_rad_vel_pit - att_rad_vel_pit_old))/dT_s*1000.0f;//2ms 500Hz
	a_yaw =  Para.set.pid_att_1level[YAW][MKP]	 	*		err_att_rad_vel_yaw	+	Para.set.pid_att_1level[YAW][MKI] * err_att_rad_yaw_vel_i + Para.set.pid_att_1level[YAW][MKD]  	*	(	-(att_rad_vel_yaw - att_rad_vel_yaw_old))/dT_s*1000.0f;//2ms 500Hz

	desired_att_rad_vel_rol_old = desired_att_rad_vel_rol;
	desired_att_rad_vel_pit_old = desired_att_rad_vel_pit;
	desired_att_rad_vel_yaw_old = desired_att_rad_vel_yaw;
	
	att_rad_vel_rol_old = att_rad_vel_rol;		
	att_rad_vel_pit_old = att_rad_vel_pit;		
	att_rad_vel_yaw_old = att_rad_vel_yaw; 

	
	delta_rol_4 =  -my_cos(alpha_r)*lsf - cff*my_sin(alpha_r);
	delta_rol_2 =  my_cos(alpha_r)*lsf + cff*my_sin(alpha_r);
	
	delta_pit_4 =  my_cos(alpha_r)*0.084f - my_sin(alpha_r)*0.03f;
	delta_pit_2 =  my_cos(alpha_r)*0.084f - my_sin(alpha_r)*0.03f;
	
	delta_yaw_4 =  my_sin(alpha_r)*lsf - cff*my_cos(alpha_r);
	delta_yaw_2 =  -my_sin(alpha_l)*lsf + cff*my_cos(alpha_l);
	
	
	//F2_LF = LPF_1_(150,dT_s*1e-3f,Out_T_b.T_x,Out_T_b.T_x);
	
	kh = LIMIT(1.0f - Health_Fac,0.0f,1.0f);
	////2#电机故障
	com_rol = (1.0f - Health_Fac)*F2*delta_rol_2;
	com_pit = (1.0f - Health_Fac)*F2*delta_pit_2;
	com_yaw = (1.0f - Health_Fac)*F2*delta_yaw_2;
	
//	qian_rol = 0.09f + In_Att.roll_d/deg2rad/10.0f*0.18f;   //0.06   0.2     0.07  0.18
//	if (In_Att.pitch_d<0)
//	{
//		 qian_pit = 0.29f + In_Att.pitch_d/deg2rad/10.0f*0.26f;   //0.3    0.06
//	}
//	else
//	{
//    qian_pit = 0.29f + In_Att.pitch_d/deg2rad/10.0f*0.24f;   //0.3 0.24
//	}
//	
//	qian_yaw = 0.00f;
	
	
	qian_rol = 0.08f;
	qian_pit = 0.45f;
	
	qian_yaw = 0.00f;
	
	
	
	
	
//	Out_T.T_roll		= 	0.0f;
//	Out_T.T_pitch 	= 	0.0f;

	Out_T.T_roll 		= 	LIMIT(Jq11*a_rol+Jq12*a_pit+Jq13*a_yaw - 0.0f*tau_d_rol- qian_rol,-5,5);
	Out_T.T_pitch 	= 	LIMIT(Jq21*a_rol+Jq22*a_pit+Jq23*a_yaw - 0.0f*tau_d_pit - qian_pit,-5,5);
	Out_T.T_yaw 	  =  	LIMIT(Jq31*a_rol+Jq32*a_pit+Jq33*a_yaw - 0.0f*tau_d_yaw,-2.5,2.5)*0.4f;

//	Out_T.T_roll 		= 	LIMIT(Jq11*a_rol+Jq12*a_pit+Jq13*a_yaw - tau_d_rol+	err_att_rad_rol*0.1,-5,5);
//	Out_T.T_pitch 	= 	LIMIT(Jq21*a_rol+Jq22*a_pit+Jq23*a_yaw - tau_d_pit - qian_pit + err_att_rad_pit*0.1,-5,5);
//	Out_T.T_yaw 	  =  	LIMIT(Jq31*a_rol+Jq32*a_pit+Jq33*a_yaw - tau_d_yaw,-2.5,2.5);

	//Out_T.T_yaw 		=		0.0f;
	
	Out_T_b.T_x = Out_T.T_roll;
	Out_T_b.T_y = sin_att_rad_rol*sin_att_rad_pit/cos_att_rad_pit*Out_T.T_roll+cos_att_rad_rol*Out_T.T_pitch+sin_att_rad_rol/cos_att_rad_pit*Out_T.T_yaw;
	Out_T_b.T_z = cos_att_rad_rol*sin_att_rad_pit/cos_att_rad_pit*Out_T.T_roll-sin_att_rad_rol*Out_T.T_pitch+cos_att_rad_rol/cos_att_rad_pit*Out_T.T_yaw;
	
//	
//		Out_T_b.T_x = Out_T.T_roll;
//	Out_T_b.T_y = Out_T.T_pitch;
//	Out_T_b.T_z = Out_T.T_yaw;
	
	LPF_1_(150,dT_s*1e-3f,Out_T_b.T_x,Out_T_b.T_x);
	LPF_1_(150,dT_s*1e-3f,Out_T_b.T_y,Out_T_b.T_y);
	LPF_1_(150,dT_s*1e-3f,Out_T_b.T_z,Out_T_b.T_z);
//	Out_T_b.T_x = 0.0f;
//	Out_T_b.T_y = 0.0f;	
////	Out_T_b.T_z = 0.0f;

//	In_Att.yaw_d = 
//	In_Att.pit_d = //期望俯仰角，直接给
//	In_Att.rol_d //期望翻滚角，通过速度环解算赋值
	
	//反馈来源，光流速度（优象/匿名），内部IMU解算
	/*
	
	OF_DX2,OF_DY2  为匿名光流反馈的X，Y速度
	
	of_rdf.gnd_vel_est_h[X], of_rdf.gnd_vel_est_h[Y] 为优象光流解算的速度，二者选1使用
	imu_data.h_acc[X],imu_data.h_acc[Y] 为IMU得到的航向坐标系下X,Y加速度，使用前加一级低通滤波
	imu_data.w_acc[Z] 为世界坐标系下Z轴加速度
	
	LPF_1_(5.0f,dT_ms*1e-3f,imu_data.h_acc[X],vel_fb_d_lpf[X]);低通滤波
	
	//三轴角速度，三轴姿态
	imu_data.pit  //俯仰姿态
	imu_data.rol  //翻滚姿态
	imu_data.yaw  //偏航姿态  单位：°
  sensor.Gyro_deg[]  //角速度  度/s
	sensor.Gyro_rad[]  //角速度  弧度/s

	*/	
	
	/*
	Out_T.T_rol = 
	Out_T.T_pit = 
	Out_T.T_yaw = 
	*/
	
}














