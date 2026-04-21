#include "DUT_Data.h"
#include "DUT_Math.h"
#include "APP_FlightCtrl.h"
#include "DUT_Filter.h"
#include "Alt_Ctrl.h"
#include "DUT_IMU.h"
#include "DUT_Icm.h"
#include "Data_Mag.h"
#include "Motor.h"
#include "DUT_RC.h"

#include "Loc_Ctrl.h"



extern s16 APP_RC_CH[CH_NUM];


extern _output_Force F_out;//定义输出xz合力

static s16 flying_cnt,landing_cnt;
void land_discriminat(s16 dT_ms);
_flight_state_st fs;
/*综合设置速度，飞行状态复位，IMU重力方向复位*/
void Flight_State_Task(u8 dT_ms,s16 *CH_N)
{

	s16 thr_deadzone;
	static float max_speed_lim,vel_z_tmp[2];
	/*设置油门摇杆量*/
	thr_deadzone = 50;
	fs.speed_set_h_norm[Z] = my_deadzone(CH_N[CH_THR],0,thr_deadzone) *0.0023f;
	fs.speed_set_h_norm_lpf[Z] += 0.5f *(fs.speed_set_h_norm[Z] - fs.speed_set_h_norm_lpf[Z]);//低通滤波
	
	/*推油门起飞*/
	if(Get_LockStatus()!=1)
	{	
		if(fs.speed_set_h_norm[Z]>0.01f && Get_Motor_State() == 1) //遥控器有值且马达准备好
		{
			Set_Takeoffstatus(1);
		}	
	}	
	fc_stv.vel_limit_z_p = MAX_Z_SPEED_UP;            //最大向上速度
	fc_stv.vel_limit_z_n = -MAX_Z_SPEED_DW;           //最大向下速度	
	if(Get_Takeoffstatus())
	{
		if(flying_cnt<1000)//800ms
		{
			flying_cnt += dT_ms;
		}
		else
		{
			/*起飞后1秒，认为已经在飞行*/
			Set_Flystatus(1);  
		}
		
		if(fs.speed_set_h_norm[Z]>0)
		{
			/*设置上升速度*/
			vel_z_tmp[0] = (fs.speed_set_h_norm_lpf[Z] *MAX_Z_SPEED_UP);
		}
		else
		{
			/*设置下降速度*/
			vel_z_tmp[0] = (fs.speed_set_h_norm_lpf[Z] *MAX_Z_SPEED_DW);
		}

		//飞控系统Z速度目标量综合设定 遥控器速度+程序控制速度+上位机设置速度
		vel_z_tmp[1] = vel_z_tmp[0] /*+ program_ctrl.vel_cmps_h[Z] + pc_user.vel_cmps_set_z*/;

		vel_z_tmp[1] = LIMIT(vel_z_tmp[1],fc_stv.vel_limit_z_n,fc_stv.vel_limit_z_p);

		fs.speed_set_h[Z] += LIMIT((vel_z_tmp[1] - fs.speed_set_h[Z]),-0.8f,0.8f);//限制增量幅度
	}
	else
	{
		fs.speed_set_h[Z] = 0 ;
	}
	float speed_set_tmp[2];
	/*速度设定量，正负参考ANO坐标参考方向*/
	fs.speed_set_h_norm[X] = (my_deadzone(+CH_N[CH_PIT],0,50) *0.0022f);//死区设置 -50 ~ +50
	fs.speed_set_h_norm[Y] = (my_deadzone(-CH_N[CH_ROL],0,50) *0.0022f);//死区设置 -50 ~ +50
		
	LPF_1_(3.0f,dT_ms*1e-3f,fs.speed_set_h_norm[X],fs.speed_set_h_norm_lpf[X]);
	LPF_1_(3.0f,dT_ms*1e-3f,fs.speed_set_h_norm[Y],fs.speed_set_h_norm_lpf[Y]);
	
	max_speed_lim = MAX_SPEED;
	
	if(Get_OF_ON() && !Get_GPS_State() )
	{
		max_speed_lim = 1.5f *Get_Wcz_Spe_or_Hei(height)->out;
		max_speed_lim = LIMIT(max_speed_lim,50,150);
	}	
	
	fc_stv.vel_limit_xy = max_speed_lim;
	
	//飞控系统XY速度目标量综合设定
	speed_set_tmp[X] = fc_stv.vel_limit_xy *fs.speed_set_h_norm_lpf[X] /*+ program_ctrl.vel_cmps_h[X]+ pc_user.vel_cmps_set_h[X]*/;
	speed_set_tmp[Y] = fc_stv.vel_limit_xy *fs.speed_set_h_norm_lpf[Y] /*+ program_ctrl.vel_cmps_h[Y]+ pc_user.vel_cmps_set_h[Y]*/;  	
	length_limit(speed_set_tmp[X],speed_set_tmp[Y],fc_stv.vel_limit_xy,fs.speed_set_h_cms);

	fs.speed_set_h[X] = fs.speed_set_h_cms[X];
	fs.speed_set_h[Y] = fs.speed_set_h_cms[Y];	
	
	/*调用检测着陆的函数*/
	land_discriminat(dT_ms);
	

//	/*倾斜过大上锁*/
//	if(Get_IMU_Data()->z_vec[Z]<0.25f)//75度
//	{
//		if(Get_MAG_Offset_flag()==1)
//		{
//			Get_IMU_Para()->G_reset = 1;
//		}
//		Set_Lockcmd(1);
//		//ANO_DT_SendString("ANGLE TOO LARGE");
//	}

	if(APP_RC_CH[AUX3]>200) 
	{
			if(Get_LockStatus()!=1)
			{
				//stop
				Set_Lockcmd(1);

			}
	}
	

	/*校准中，复位重力方向*/
	if(Get_GYRO_Offset_flag() != 0 || Get_ACC_Offset_flag() != 0)// ||sensor.acc_z_auto_CALIBRATE)
	{
		Get_IMU_Para()->G_reset = 1;
	}

	/*复位重力方向时，认为传感器失效*/
	if(Get_IMU_Para()->G_reset == 1)
	{
		Set_IMU_State(0);     //flag.sensor_imu_ok=0;
		//LED_STA.rst_imu = 1;    //未在其它地方用到
		WCZ_Data_Reset(); //复位高度数据融合
	}
	else if(Get_IMU_Para()->G_reset == 0)
	{	
		if(Get_IMU_State() == 0)
		{
			Set_IMU_State(1);  //flag.sensor_imu_ok=0;
			//LED_STA.rst_imu = 0;    //未在其它地方用到
			ANO_DT_SendString("IMU OK!");
		}
	}
	
	/*飞行状态复位*/
	if(Get_LockStatus() == 1)
	{
		Set_Flystatus(0);
		landing_cnt = 0;
		Set_Takeoffstatus(0);
		flying_cnt = 0;
		
		Set_RclossbackhomeStatus(0);  //flag.rc_loss_back_home = 0;
		
	}
	

}

/*降落检测*/

static s16 ld_delay_cnt ;
void land_discriminat(s16 dT_ms)
{
	/*油门归一值小于0.1  或者启动自动降落*/
	if((fs.speed_set_h_norm[Z] < 0.1f) || Get_Autotakeoffstatus() == AUTO_LAND)
	{
		if(ld_delay_cnt>0)
		{
			ld_delay_cnt -= dT_ms;
		}
	}
	else
	{
		ld_delay_cnt = 200;
	}
	
	/*意义是：如果向上推了油门，就需要等垂直方向加速度小于200cm/s2 保持200ms才开始检测*/	
	if(ld_delay_cnt <= 0 && (Get_Rc_thr_low() || Get_Autotakeoffstatus() == AUTO_LAND) )
	{
		/*油门最终输出量小于250并且没有在手动解锁上锁过程中，z方向速度小于20，持续1.5秒，认为着陆，然后上锁*/
		if( F_out.Fz_b <250 && Get_LockStatus() == 0 && ABS(Get_Wcz_Spe_or_Hei(speed)->out)<20 && Get_Locking() != 2)
		{
			if(landing_cnt<1500)
			{
				landing_cnt += dT_ms; 
			}
			else
			{
				flying_cnt = 0;
				Set_Takeoffstatus(0);
				landing_cnt =0;	
				Set_Lockcmd(1);			
				Set_Flystatus(0);
			}
		}
		else
		{
			landing_cnt = 0;
		}
	}
	else
	{
		landing_cnt  = 0;
	}
}

//u8 speed_mode_old = 255;
u8 flight_mode_old = 255;

/*设置姿态稳定，定点，返航三种模式*/
void Flight_Mode_Set(u8 dT_ms)
{

	//CH_N[]+1500为上位机显示通道值
	if(Get_APP_RC_CH()[AUX1]>0)//接收机失控值，需要手工设置遥控器
	{
		//遥控设置的接收机输出的失控保护的信号。
		//SetAno_ChlosssafeStatus(1);
	}
	else
	{
		Set_ChlosssafeStatus(0);
		if(/*Get_APP_RC_CH()[AUX2]<-300*/ 0)   //姿态稳定
		{
			Set_Flight_Mode(ATT_STAB);
		}
		else if(/*Get_APP_RC_CH()[AUX2]<200*/ 1)   //定点
		{
			Set_Flight_Mode(LOC_HOLD);
		}

	}
	if(flight_mode_old != Get_Flight_Mode()) //摇杆对应模式状态改变
	{
		flight_mode_old = Get_Flight_Mode();
		
		Set_RclossbackhomeStatus(0);   //flag.rc_loss_back_home =0
		
	}
}
