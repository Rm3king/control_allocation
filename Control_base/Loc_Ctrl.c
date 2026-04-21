#include "Loc_Ctrl.h"
#include "Obs_Loc.h"
#include "DUT_IMU.h"
#include "PID.h"
#include "APP_FlightCtrl.h"
#include "Data_of.h"
#include "DUT_Filter.h"
#include "Att_Ctrl.h"
#include "DUT_RC.h"
#include "Drv_laser.h"
#include "CalculatePower.h"
#include "Alt_Ctrl.h"
#define dT_Alt 0.011f

float vel_fb_d_lpf[3];  //DDD
extern _fix_inte_filter_st wcz_spe_fus,wcz_hei_fus;
extern OF_Data_2 OF_data;
extern _input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算
extern _imu_st imu_data;
extern float sin_att_rad_rol, sin_att_rad_pit, sin_att_rad_yaw;
extern float cos_att_rad_rol, cos_att_rad_pit, cos_att_rad_yaw;

volatile float Fx;//合力
volatile float Fy;
volatile float Fz;

volatile float h_UAV;//高度
volatile float h_UAV1;//高度
volatile float h_last;//历史高度记录
volatile float expect_h; //对期望z轴速度积分得到的期望高度，需要注意的是如果没有在起飞状态需要将这个高度与当前高度关联

volatile float Vz_d;//位置控制器输出期望速度

volatile float abs_err_Vx;//速度误差绝对值
volatile float abs_err_Vy;//

volatile float err_Vx_n2_5;//速度误差的11/13次方
volatile float err_Vy_n2_5;//
volatile float err_Vz_n2_5;

volatile float err_Pz;//高度误差

volatile float err_Vx_i;//角度误差积分
volatile float err_Vy_i;
volatile float err_Vz_i;
volatile float err_Pz_i;//


extern _obs_f obs_F;//输出三轴转矩
_input_Vel Vel_set;//定义输入三轴速度
_output_Force F_out;//定义输出xz合力

extern s16 APP_RC_CH[CH_NUM];

//速度环控制
void Velocity_controler(u16 dT_s)//需要输入执行周期
{	
//		if(Get_LockStatus())
//		return;
	float err_Vx;//速度误差
	float err_Vy;//
	float err_Vz;//
	//从遥控器/程序/数传设定获得期望速度
	//三轴期望速度直接从 fs.speed_set_h 获得，该变量为长度为3的数组，三轴航向速度，量程+-500
	//这是为了方便寻找，如果为了更快可以直接调用

//	//姿态
//	att_rol = imu_data.rol;//单位度
//	att_pit = imu_data.pit;
//	att_yaw = imu_data.yaw;
	
  //期望偏航角速度 = 遥控器获得期望角速度 + 程控期望角速度 + 地面站期望角速度
//	In_Att.yaw_d += my_deadzone(CH_N[CH_YAW],0,50)/30*dT_s;//15度每秒	
//////////////////////////////////////////////////////////////////////////////	
	//航向坐标系三轴期望速度
	Vel_set.Vx_d =  my_deadzone(APP_RC_CH[CH_PIT],0,50)/225.0f;//X轴期望速度
	Vel_set.Vy_d =  my_deadzone(APP_RC_CH[CH_ROL],0,50)/225.0f;//Y轴期望速度
	Vel_set.Vz_d = -my_deadzone(APP_RC_CH[CH_THR],0,50)/450.0f;//Z轴期望速度  //450
	
	//原先高度环处理包含一个自动起降任务，这个任务会产生一个自动起降速度，在这里将这个函数摒弃
//	expect_h += Vel_set.Vz_d * dT_s/1000.0f;//Z轴积分成高度

	if(Get_Motor_State() == 1)//正在飞行中
	{
		expect_h += Vel_set.Vz_d * dT_s/1000.0f;
	}
	else
	{
		expect_h = h_UAV;
	}
	
	
	if( expect_h < -3.0f)////////////////////////////////////////////////////////////////////////////////////////////////////////////
   {
		expect_h = -3.0f;
   } else if( expect_h > 1){
		expect_h = 1;
	 } else{
	 }

//	h = - OF_ALT * 0.01f;//光流高度
	h_UAV = - wcz_hei_fus.out * 0.01f;
//	 	h_UAV  = - Get_ref_height_used() * 0.01f;//气压计融合tof高度
//		h_UAV1 = - Get_ref_tof_height() * 0.01f;//tof高度

	
	//err_Pz = expect_h - h;
	
	////////////////////////
	LPF_1_(100.0f,dT_s/1000.0f,imu_data.h_acc[X],vel_fb_d_lpf[X]);
	LPF_1_(100.0f,dT_s/1000.0f,imu_data.h_acc[Y],vel_fb_d_lpf[Y]);	
	LPF_1_(100.0f,dT_s/1000.0f,- wcz_spe_fus.out * 0.01f,Vz);//实际高度低通滤波
	Vx = ( OF_data.dx*0.01f + dT_s/1000.0f *vel_fb_d_lpf[X]*0.01f*0.2f)*Para.set.pid_loc_2level[MKP];  //因为这是20ms
	Vy = (-OF_data.dy*0.01f - dT_s/1000.0f *vel_fb_d_lpf[Y]*0.01f*0.2f)*Para.set.pid_loc_2level[MKP];
	
	
	err_Vx = Vel_set.Vx_d - Vx;//速度误差
	err_Vy = Vel_set.Vy_d - Vy;//
	err_Vz = Para.set.pid_alt_2level[MKP]*(expect_h - h_UAV) - Vz;//
//	err_Vz = Vel_set.Vz_d - Vz;//

	if(APP_RC_CH[AUX1]>200) 
	{
		
		LIMIT(obs_F.F_obs_x,-6.0f,6.0f);
		LIMIT(obs_F.F_obs_y,-6.0f,6.0f);
		LIMIT(obs_F.F_obs_z,-8.0f,8.0f);
	}
	else
	{
		obs_F.F_obs_x=0;
		obs_F.F_obs_y=0;
		obs_F.F_obs_z=0;
		
	}

	 
  //err_Vx_n2_5 = calculatePower_n2_5(err_Vx);//误差的-2/5次方，变号	
  //err_Vy_n2_5 = calculatePower_n2_5(err_Vy*10.0f)/0.398f;
	//err_Vz_n2_5 = calculatePower_n2_5(err_Vz*10.0f)/0.398f;

  Fx = m*((Para.set.pid_loc_1level[MKP]*1.02f)  *err_Vx ) - obs_F.F_obs_x 	+ Dx*Vx*fabs(Vx)*2;//+ Dx*Vx*fabs(Vx)
	Fy = m*((Para.set.pid_loc_1level[MKP]*0.84f)  *err_Vy ) - obs_F.F_obs_y 	+ Dy*Vy*fabs(Vy)*2;//
	Fz = m*((Para.set.pid_alt_1level[MKP])        *err_Vz ) - obs_F.F_obs_z  	+ Dz*Vz*fabs(Vz)*2 - m*g;//- Dz*Vz*fabs(Vz)err_Pz

		if( Fx < -3)
   {
		Fx = -3;
   } else if( Fx > 6){
		Fx = 6;
	 } else{
	 }

		if( Fy < -8)
   {
		Fy = -8;
   } else if( Fy > 8)
	 {
		Fy = 8;
	 } else{
	 }
	 
		if( Fz < -25)
   {
		Fz = -25;
   } else if( Fz > 8){
		Fz = 8;
	 } else{
	 }
	 
	//反馈来源，光流速度（优象/匿名），内部IMU解算
	/*
	OF_DX2,OF_DY2  为匿名光流反馈的X，Y速度
	of_rdf.gnd_vel_est_h[X], of_rdf.gnd_vel_est_h[Y] 为优象光流解算的速度，二者选1使用
	imu_data.h_acc[X],imu_data.h_acc[Y] 为IMU得到的航向坐标系下X,Y加速度，使用前加一级低通滤波
	imu_data.w_acc[Z] 为世界坐标系下Z轴加速度
	wcz_hei_fus.out   世界坐标系下计算得到的高度
	LPF_1_(5.0f,dT_ms*1e-3f,imu_data.h_acc[X],vel_fb_d_lpf[X]);低通滤波
	
	//三轴角速度，三轴姿态
	imu_data.pit  //俯仰姿态
	imu_data.rol  //翻滚姿态
	imu_data.yaw  //偏航姿态
  sensor.Gyro_deg  //角速度
	*/
	
	Velocity_Decoupler();
}

//速度环解耦
void Velocity_Decoupler(void)
{
	//中间变量解耦
//phid = atan( (Fxd*sin(psi)-Fyd*cos(psi)) / (Fxd*sin(theta)*cos(psi)+Fyd*sin(theta)*sin(psi)+Fzd*cos(theta)) );
//Fxb = Fxd*cos(theta)*cos(psi)+Fyd*cos(theta)*sin(psi)-Fzd*sin(theta);
//Fzb = (Fxd*sin(theta)*cos(psi)+Fyd*sin(theta)*sin(psi)+Fzd*cos(theta))/cos(phid);

/*地面台架1/2*/
    //F_out.Fx_b    = 0;
	//F_out.Fz_b    = -0.6f*m*g/cos_att_rad_rol;

/*实际飞行2/2*/
	In_Att.roll_d =  atan((Fx*sin_att_rad_yaw-Fy*cos_att_rad_yaw)/(Fx*sin_att_rad_pit*cos_att_rad_yaw+Fy*sin_att_rad_pit*sin_att_rad_yaw+Fz*cos_att_rad_pit) );
	F_out.Fx_b    =  Fx*cos_att_rad_pit*cos_att_rad_yaw+Fy*cos_att_rad_pit*sin_att_rad_yaw-Fz*sin_att_rad_pit;
	F_out.Fz_b    = (Fx*sin_att_rad_pit*cos_att_rad_yaw+Fy*sin_att_rad_pit*sin_att_rad_yaw+Fz*cos_att_rad_pit)/cos_att_rad_rol;
	 // F_out.Fz_b    = -1.6f*m*g/2.0f;
}


//void Loc1_Ctrl(u16 dT_ms)
//{

//}


