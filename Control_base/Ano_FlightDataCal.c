#include "Ano_FlightDataCal.h"
#include "Ano_Imu.h"
#include "Drv_icm20602.h"
#include "Ano_MagProcess.h"
#include "Drv_spl06.h"
#include "Drv_ak8975.h"
#include "Ano_MotionCal.h"
#include "Ano_Sensor_Basic.h"
#include "Ano_FlightCtrl.h"
#include "Bsp_led.h"
#include "Ano_OF.h"
#include "Drv_Laser.h"


/*============================================================================
更新：
201908022235-Jyoun：调整wcz_acc_use的滤波系数。


===========================================================================*/

//u16 test_time_cnt;//没用到？删除
void Fc_Sensor_Get()//1ms
{
	static u8 cnt;
	if(flag.start_ok)
	{
		/*读取陀螺仪加速度计数据*/
		Drv_Icm20602_Read();
		
		cnt ++;
		cnt %= 20;
		if(cnt==0)  //20ms读一次 磁力计与气压计
		{
			/*读取电子罗盘磁力计数据*/
			Drv_AK8975_Read();
			/*读取气压计数据*/
			baro_height = (s32)Drv_Spl0601_Read();
		}
	}	
//	test_time_cnt++;

}

extern s32 sensor_val_ref[];

static u8 reset_imu_f;
void IMU_Update_Task(u8 dT_ms)
{


	
////////////////////////////////////////////////////////////////////////		
			/*如果解锁，准备飞行，复位重力复位标记和磁力计复位标记*/
				if(flag.unlock_sta )
				{
					imu_state.G_reset = imu_state.M_reset = 0;
					reset_imu_f = 0;
				}
				else 
				{
					if(flag.motionless == 0)
					{
//						imu_state.G_reset = 1;//自动复位
						//sensor.gyr_CALIBRATE = 2;
					}	
					
					if(reset_imu_f==0 )//&& flag.motionless == 1)
					{
						imu_state.G_reset = 1;//自动复位	
						sensor.gyr_CALIBRATE = 2;//校准陀螺仪，不保存
						reset_imu_f = 1;     //已经置位复位标记
					}
								
				}
									
				if(0) 
				{
					imu_state.gkp = 0.0f;
					imu_state.gki = 0.0f;
					
				}
				else
				{
					if(0)
					{
						imu_state.gkp = 0.2f;
					}
					else
					{
						/*设置重力互补融合修正kp系数*/
						imu_state.gkp = 0.2f;//0.4f;
					}
					
					/*设置重力互补融合修正ki系数*/
					imu_state.gki = 0.01f;
					
					/*设置罗盘互补融合修正ki系数*/
					imu_state.mkp = 0.1f;
				}
				
				imu_state.M_fix_en = sens_hd_check.mag_ok;		//磁力计修正使能
	
				
				/*姿态计算，更新，融合*/
				IMU_update(dT_ms *1e-3f, &imu_state,sensor.Gyro_rad, sensor.Acc_cmss, mag.val,&imu_data);//x3_dT_1[2] * 0.000001f
//////////////////////////////////////////////////////////////////////	
}

static s16 mag_val[3];
void Mag_Update_Task(u8 dT_ms)
{

	Mag_Get(mag_val);
//	/*转换坐标轴为ANO坐标*/
//	mag_val[0] = +t[0];
//	mag_val[1] = -t[1];
//	mag_val[2] = -t[2];	
	Mag_Data_Deal_Task(dT_ms,mag_val,imu_data.z_vec[Z],sensor.Gyro_deg[X],sensor.Gyro_deg[Z]);
	
}

//baro_height 气压计高度数据
s32 baro_height,baro_h_offset,ref_height_get_1,ref_height_get_2,ref_height_used;
s32 baro2tof_offset,tof2baro_offset;

float baro_fix1,baro_fix2,baro_fix;

static u8 wcz_f_pause;
float wcz_acc_use;			


// = 0.03f imu_data.w_acc[Z] +（1-0.03） wcz_acc_use
// 一阶低通滤波器，0.03f为滤波系数，wcz_acc_use，这个表示实际使用的z轴加速度
void WCZ_Acc_Get_Task()//最小周期
{
	wcz_acc_use += 0.03f *(imu_data.w_acc[Z] - wcz_acc_use);
}

//void Baro_Get_Task()
//{
////			ref_height_get += LIMIT((s32)user_spl0601_get() - ref_height_get,-20,20 );
////	baro_height =(s32)user_spl0601_get();
//}

u16 ref_tof_height;
static u8 baro_offset_ok,tof_offset_ok;  //baro 气压计，气压计偏移的值OK，激光偏移值OK
void WCZ_Fus_Task(u8 dT_ms)
{
	
	if(flag.taking_off)  //如果起飞，起飞标志位，标志位是起飞了置1，没起飞置0
	{
		baro_offset_ok = 2; //气压偏移标志位置2，从而执行相对高度计算
	}
	else
	{
		if(baro_offset_ok == 2)
		{
			baro_offset_ok = 0;  //未起飞时，将气压偏移标志清零
		}
		//reset
		tof2baro_offset = 0;//光流偏移标志位也清0
	}
	
	if(baro_offset_ok >= 1)//(flag.taking_off)起飞后，计算相对高度
	{
		ref_height_get_1 = baro_height - baro_h_offset + baro_fix  + tof2baro_offset;//气压计相对高度，切换点跟随TOF
		//baro_height是原始数据，baro_h_offset是偏移，baro_fix应该是修正值，但一直是0，后是tof和气压计测量数据的差
	}
	else
	{
		if(baro_offset_ok == 0 )
		{
			baro_h_offset = baro_height;  //未起飞时，当前高度值即为气压计偏移量
			if(flag.sensor_imu_ok)        //如果IMU正常
			{
				baro_offset_ok = 1;         //此时的相对高度计算前两项为0
			}
		}
	}
	
	if((flag.flying == 0) && flag.auto_take_off_land == AUTO_TAKE_OFF	)//flag.flying起飞一秒之后置1，
	{
		wcz_f_pause = 1;		
		baro_fix = 0;
	}
	else
	{
		wcz_f_pause = 0;		
		if(flag.taking_off == 0)
		{
			baro_fix1 = 0;
			baro_fix2 = 0;				
		}
		baro_fix2 = -BARO_FIX;		
		baro_fix = baro_fix1 + baro_fix2 - BARO_FIX;//+ baro_fix3;
	}
	
	if((sens_hd_check.of_df_ok || sens_hd_check.of_ok) && baro_offset_ok) //TOF或者OF硬件正常，且气压计记录相对值以后
	{
		if(switchs.tof_on || switchs.of_tof_on) //TOF数据有效 或 光流数据有效
		{
			if(switchs.of_tof_on) //光流带TOF，光流优先
			{
				ref_tof_height = jsdata.of_alt ;  //用光流的数据
			}
			else//switchs.tof_on
			{
//				ref_tof_height = Laser_height_mm/10;
			}			
			//
			if(tof_offset_ok == 0)  //tof偏移标志位为零时，只执行一次
			{
				baro2tof_offset = ref_height_get_1 - ref_tof_height ; //记录TOF切换点		减去激光的值
				tof_offset_ok = 1;
			}
			//
			ref_height_get_2 = ref_tof_height + baro2tof_offset;//TOF参考高度，切换点跟随气压计				
			ref_height_used = ref_height_get_2;  //如果激光或光流 有效，此时使用ref_height_get_2，否则使用ref_height_get_1
			
			tof2baro_offset += 0.5f *((ref_height_get_2 - ref_height_get_1) - tof2baro_offset);//记录气压计切换点，气压计波动大，稍微滤波一下
			//等效：tof2baro_offset = 0.5f *(ref_height_get_2 - ref_height_get_1) + 0.5f *tof2baro_offset;
			//tof2baro_offset = ref_height_get_2 - ref_height_get_1;
		}
		else  //tof不可用，只能用气压计的数据
		{			
			tof_offset_ok = 0;			
			ref_height_used = ref_height_get_1 ;
		}
	}
	else
	{
		ref_height_used = ref_height_get_1;
	}
	
	//世界z方向高度信息融合
	WCZ_Data_Calc(dT_ms,wcz_f_pause,(s32)wcz_acc_use,(s32)(ref_height_used));

}


///////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////



