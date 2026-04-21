#include <stdint.h>
#include "Alt_Ctrl.h"
#include "DUT_Data.h"
#include "Motor.h"
#include "DUT_Filter.h"
#include "Drv_spl06.h"
#include "DUT_IMU.h"
#include "Drv_laser.h"
#include "APP_FlightCtrl.h"
#include "OnekeyFlightCtrl.h"

#define N_TIMES 5
static _inte_fix_filter_st wcz_acc_fus;
_fix_inte_filter_st wcz_spe_fus,wcz_hei_fus;
s32 ref_tof_height,baro_height,ref_height_used;
static u8 baro_offset_ok,tof_offset_ok;

/**********************************************************************************************************
*函 数 名: Get_baro_height
*功能说明: 气压计数据读取
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
s32 Get_baro_height(void)    //1ms
{
			/*读取气压计数据*/
		return	baro_height;
}
/**********************************************************************************************************
*函 数 名: Get_ref_tof_height
*功能说明: 读取激光高度
*形    参: 无
*返 回 值: 激光高度
**********************************************************************************************************/
s32 Get_ref_tof_height(void)
{
		return	ref_tof_height;	
}
/**********************************************************************************************************
*函 数 名: Get_ref_height_used
*功能说明: 读取激光和气压计高度
*形    参: 无
*返 回 值: 激光高度
**********************************************************************************************************/
s32 Get_ref_height_used(void)
{
		return	ref_height_used;	
}
/**********************************************************************************************************
*函 数 名: Baro_Sensor_Get
*功能说明: 气压计数据读取
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
void Baro_Sensor_Get()    //1ms
{
	static u8 cnt;
	if(Get_Startstatus())   //判断程序是否开始运行
	{
		cnt ++;
		cnt %= 20;
		if(cnt==0)
		{
			/*读取气压计数据*/
			baro_height = (s32)Drv_Spl0601_Read();
		}
	}	
}
/**********************************************************************************************************
*函 数 名: WCZ_Acc_Get_Task
*功能说明: 加速度滤波
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
static float wcz_acc_use;			
void WCZ_Acc_Get_Task()  //最小周期
{
	wcz_acc_use += 0.03f *(Get_IMU_Data()->w_acc[Z] - wcz_acc_use);
}


/**********************************************************************************************************
*函 数 名: WCZ_Data_Calc
*功能说明: 计算融合后的高度，速度，加速度数据
*形    参: 调用函数间隔时间，经过滤波后z方向的加速度，参考高度
*返 回 值: 无
**********************************************************************************************************/
static void WCZ_Data_Calc(u8 dT_ms,s32 wcz_acc_get,s32 ref_height)
{
	static u8 cyc_xn;
	float ntimes_hz;
	static s32 ref_height_old,wcz_ref_speed_old,wcz_ref_speed,wcz_ref_acc;
	
	ntimes_hz = safe_div(1000,dT_ms,0)/N_TIMES;
	
	cyc_xn ++;
	cyc_xn %= N_TIMES;
	
	if(cyc_xn == 0)
	{
		wcz_ref_speed = (ref_height - ref_height_old) *ntimes_hz;
		
		wcz_ref_acc = (wcz_ref_speed - wcz_ref_speed_old) *ntimes_hz;
		
		ref_height_old = ref_height;	
		wcz_ref_speed_old = wcz_ref_speed;
	
	}	
	wcz_acc_fus.fix_ki = 0.1f;
	wcz_acc_fus.in_est = wcz_acc_get;
	wcz_acc_fus.in_obs = wcz_ref_acc;
	wcz_acc_fus.ei_limit = 100;
	inte_fix_filter(dT_ms*1e-3f,&wcz_acc_fus);       //互补滤波得到z方向的加速度值

	
	wcz_spe_fus.fix_kp = 0.6f;
	wcz_spe_fus.in_est_d = wcz_acc_fus.out;
	wcz_spe_fus.in_obs = wcz_ref_speed;
	wcz_spe_fus.e_limit = 100;
	fix_inte_filter(dT_ms*1e-3f,&wcz_spe_fus);      //互补滤波得到z方向的速度值
	
	
	wcz_hei_fus.fix_kp = 0.3f;
	wcz_hei_fus.in_est_d = wcz_spe_fus.out;
	wcz_hei_fus.in_obs = ref_height;
	wcz_hei_fus.e_limit = 200;
	fix_inte_filter(dT_ms*1e-3f,&wcz_hei_fus);	    //互补滤波得到z方向的高度值
}
/**********************************************************************************************************
*函 数 名: WCZ_Data_Reset
*功能说明: 复位高度融合数据
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
void WCZ_Data_Reset()
{
	wcz_acc_fus.out = 0;
	wcz_acc_fus.ei = -wcz_acc_use;
	
	wcz_spe_fus.out = 0;
	wcz_spe_fus.e = 0;

	wcz_hei_fus.out = 0;
	wcz_hei_fus.e = 0;	

}
/**********************************************************************************************************
*函 数 名: Get_Wcz_Acc
*功能说明: 获取融合后的加速度
*形    参: 无
*返 回 值: 融合后的加速度
**********************************************************************************************************/
_inte_fix_filter_st *Get_Wcz_Acc(void)
{
	return &wcz_acc_fus;
}
/**********************************************************************************************************
*函 数 名: Get_Wcz_Spe_or_He
*功能说明: 获取融合后的速度或者高度
*形    参: 选择速度/高度
*返 回 值: 融合后的数据
**********************************************************************************************************/
_fix_inte_filter_st *Get_Wcz_Spe_or_Hei(u8 choice)
{
	if(choice==speed) return &wcz_spe_fus;
	if(choice==height) return &wcz_hei_fus;
}
/**********************************************************************************************************
*函 数 名: WCZ_Fus_Task
*功能说明: 激光以及气压计高度数据处理
*形    参: 调用函数间隔时间
*返 回 值: 无
**********************************************************************************************************/
void WCZ_Fus_Task(u8 dT_ms)
{
	static s32 tof2baro_offset,ref_height_get_1,baro_h_offset,baro2tof_offset,ref_height_get_2;
	if(Get_Takeoffstatus())
	{
		baro_offset_ok = 2;
	}
	else
	{
		if(baro_offset_ok == 2)
		{
			baro_offset_ok = 0;
		}
		tof2baro_offset = 0;  //重置偏离值
	}
	
	if(baro_offset_ok >= 1)  //flag.taking_off
	{
		ref_height_get_1 = baro_height - baro_h_offset + tof2baro_offset;//气压计经过TOF修正后的高度
	}
	else
	{
		if(baro_offset_ok == 0 )
		{
			baro_h_offset = baro_height;
			if(Get_IMU_State())   //flag.sensor_imu_ok
			{
				baro_offset_ok = 1;
			}
		}
	}
	
	if((Get_OF_State()||Get_Ano_OF_State()) && baro_offset_ok)   //任一光流硬件正常，且气压计记录相对值以后
	{
		if(Get_TOF_Valid() || Get_Ano_TOF_Valid())   //任一激光数据有效
		{
			if(Get_Ano_TOF_Valid()) //匿名光流激光模块优先
			{
				ref_tof_height = Get_Ano_Laser_height()->alt1;
				//ANO_DT_SendStrVal("",ref_tof_height);
			}
			else
			{
				ref_tof_height = Get_Laser_height()/10;
			}
			if(tof_offset_ok == 0)
			{
				baro2tof_offset = ref_height_get_1 - ref_tof_height ; //记录TOF相对气压计偏差值		
				tof_offset_ok = 1;
			}
			ref_height_get_2 = ref_tof_height + baro2tof_offset; //TOF参考高度，经过气压计修正				
			ref_height_used = ref_height_get_2;    //优先使用tof参考高度	
			tof2baro_offset += 0.5f *((ref_height_get_2 - ref_height_get_1) - tof2baro_offset); //记录气压计相对TOF偏差值并进行滤波		
		}
		else
		{
			tof_offset_ok = 0;
			ref_height_used = ref_height_get_1 ;
		}
	}
	else
	{
		ref_height_used = ref_height_get_1;
	}
	WCZ_Data_Calc(dT_ms,(s32)wcz_acc_use,(s32)(ref_height_used)); //世界z方向高度信息融合
}

//float alt_ctrl_exp_speed1,alt_ctrl_exp_height,alt_ctrl_fb_height,alt_ctrl_exp_speed2,alt_ctrl_fb_speed;
//struct PID Alt2_PID = {PID_Get,{DefinePIDarg}};  //定义高度环PID结构体
//struct PID Alt1_PID = {PID_Get,{DefinePIDarg}};  //定义高度速度环PID结构体

//void Alt2_PID_Init()
//{
//	Alt2_PID.PIDcoe.DefinePIDarg(&Alt2_PID.PIDcoe,0.00f,Para.set.pid_alt_2level[MKI],0.00f,Para.set.pid_alt_2level[MKD],Para.set.pid_alt_2level[MKP]);     //PID系数结构体,前馈系数,积分系数,期望微分系数,反馈微分系数,比例系数
//}

//static s16 auto_off_speed;

//void Alt2_Ctrl(float dT_s)
//{
//		auto_off_speed=Auto_Take_Off_Task(1000*dT_s);
//	
//		alt_ctrl_exp_speed2 = fs.speed_set_h[Z]+auto_off_speed;   //速度设定（遥控+程控）

//		alt_ctrl_exp_height += alt_ctrl_exp_speed2 *dT_s;   //获取期望高度（速度经时间积分）
//		alt_ctrl_exp_height = LIMIT(alt_ctrl_exp_height,alt_ctrl_fb_height - 200,alt_ctrl_fb_height + 200);   //期望高度限幅

//    alt_ctrl_fb_height = (int32_t)wcz_hei_fus.out;                    //反馈为融合后的高度
//	
//	
//		if(Get_Takeoffstatus() == 1)
//		{
//			Alt2_PID.PID_Get(&Alt2_PID,dT_s,0,alt_ctrl_exp_height,alt_ctrl_fb_height,100,0);  //PID结构体，调用周期，前馈，期望，反馈，误差限幅，误差积分限幅
//		}
//		else
//		{
//			alt_ctrl_exp_height = alt_ctrl_fb_height;
//			Alt2_PID.out = 0;
//		}
//		
//		Alt2_PID.out = LIMIT(Alt2_PID.out,-150,150);
//}

//void Alt1_PID_Init()
//{
//	Alt1_PID.PIDcoe.DefinePIDarg(&Alt1_PID.PIDcoe,0.00f,Para.set.pid_alt_1level[MKI],0.00f,0.00f,Para.set.pid_alt_1level[MKP]);     //PID系数结构体,前馈系数,积分系数,期望微分系数,反馈微分系数,比例系数
//}

//static float err_i_comp,w_acc_z_lpf;
//float Alt1_PID_real_out;    //最终输出值

//void Alt1_Ctrl(float dT_s)
//{
//		u8 out_en;
//		out_en = (Get_Takeoffstatus() != 0) ? 1 : 0;
//	
//		alt_ctrl_exp_speed1 = 0.6f *fs.speed_set_h[Z] + Alt2_PID.out;//速度前馈0.6f，直接给速度
//	
//		w_acc_z_lpf += 0.2f *(Get_IMU_Data()->w_acc[Z] - w_acc_z_lpf); //低通滤波
//		alt_ctrl_fb_speed = wcz_spe_fus.out + Para.set.pid_alt_1level[MKD] *w_acc_z_lpf;//高度速度反馈赋值
//		
//		Alt1_PID.PID_Get(&Alt1_PID,dT_s,0,alt_ctrl_exp_speed1,alt_ctrl_fb_speed,100,(THR_INTE_LIM *10 - err_i_comp )*out_en);  //PID结构体，调用周期，前馈，期望，反馈，误差限幅，误差积分限幅	
//	
//		if(Get_Takeoffstatus() == 1)
//		{
//			LPF_1_(1.0f,dT_s,THR_START *10,err_i_comp); //err_i_comp = THR_START *10;			
//		}
//		else
//		{
//			err_i_comp = 0;
//		}
//		
//		Alt1_PID_real_out = out_en *(Alt1_PID.out + err_i_comp);   //若飞机不在起飞状态，输出为0
//	
//		Alt1_PID_real_out = LIMIT(Alt1_PID_real_out,0,MAX_THR_SET *10);	
//	
//		Set_Motor(Alt1_PID_real_out,Motor_THR);
//}


//PIDtype* Get_Alt1_Data(void)
//{
//	return &Alt1_PID;
//}

//PIDtype* Get_Alt2_Data(void)
//{
//	return &Alt2_PID;
//}