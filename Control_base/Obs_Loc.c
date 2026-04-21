#include "Loc_Ctrl.h"
#include "DUT_IMU.h"
#include "DUT_Data.h"
#include "PID.h"
#include "APP_FlightCtrl.h"
#include "Data_of.h"
#include "DUT_Filter.h"
#include "Att_Ctrl.h"
#include "DUT_RC.h"
#include "Drv_laser.h"
#include "Obs_Loc.h"
#include "CalculatePower.h"

extern _fix_inte_filter_st wcz_spe_fus,wcz_hei_fus; 


_obs_f obs_F;//输出观测力
_obs_v obs_V;

////输出观测速度
//typedef struct
//{
//	float obs_Vx;
//	float obs_Vy;
//	float obs_Vz;
//}_obs_v;
////---	高度控制速度环PID参数	
//	Para.set.pid_alt_1level[MKI] = 0.0f;
////---	高度控制高度环PID参数
//	Para.set.pid_alt_2level[MKI] = 0.2f;
////---	位置控制速度环PID参数	
//	Para.set.pid_loc_1level[MKI] = 0.0f;
////---	位置控制位置环PID参数
//	Para.set.pid_loc_2level[MKI] = 0.0f;

void location_obs(u8 nms_Call)//需要输入执行周期,6ms
{
	float err_obs_vx;//速度观测误差
	float err_obs_vy;
	float err_obs_vz;
	
	float err_obs_x_speed_n2_5;//速度观测误差
	float err_obs_y_speed_n2_5;
	float err_obs_h_speed_n2_5;
	
//	obs_F.F_obs_x=0;
//	obs_F.F_obs_y=0;
//	obs_F.F_obs_z=0;
	
	obs_F.F_obs_x  	+= -Para.set.pid_loc_1level[MKI]*(obs_V.obs_Vx - Vx)*nms_Call/1000.0f;
	obs_F.F_obs_y 	+= -Para.set.pid_loc_1level[MKI]*(obs_V.obs_Vy - Vy)*nms_Call/1000.0f;
	obs_F.F_obs_z 	+= -Para.set.pid_alt_1level[MKI]*(obs_V.obs_Vz - Vz)*nms_Call/1000.0f;

	obs_V.obs_Vx += (- Para.set.pid_loc_2level[MKI]* (obs_V.obs_Vx - Vx)	+	( cos_att_rad_pit*F_out.Fx_b + cos_att_rad_rol*sin_att_rad_pit*F_out.Fz_b + obs_F.F_obs_x)/m			)*nms_Call/1000.0f;//速度观测值
	obs_V.obs_Vy += (- Para.set.pid_loc_2level[MKI]* (obs_V.obs_Vy - Vy)	+	(                                             -sin_att_rad_rol*F_out.Fz_b + obs_F.F_obs_y)/m			)*nms_Call/1000.0f;
	obs_V.obs_Vz += (- Para.set.pid_alt_2level[MKI]* (obs_V.obs_Vz - Vz)	+	(-sin_att_rad_pit*F_out.Fx_b + cos_att_rad_pit*cos_att_rad_rol*F_out.Fz_b + obs_F.F_obs_z + m*g)/m)*nms_Call/1000.0f;
}




