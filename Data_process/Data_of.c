/*匿名光流与 优象光流数据处理与解耦合*/
/*
 * 描述    ：对优像光流(UP_OF)传回的数据进行处理，并解除因机体俯仰、横滚旋转
             而造成光流输出的耦合，也称作“旋转解耦”或“旋转补偿”。然后与高度
						 进行换算得到地面速度，再与加速度计测量数据进行融合，得到更稳定
						 的地面速度输出。
 增加优像光流朝上的光流解算程序。
本版备注：优像光流安装方向还是接线方朝左（俯视飞机），需要先设定参照物的高度。


*/
#include "main.h"
#include "Data_of.h"
#include "Drv_laser.h"
#include "DUT_Filter.h"
#include "DUT_IMU.h"

u8 of_buf_update_flag;

#define UPOF_PIXELPDEG_X    160.0f       //每1角度对应的像素个数，与分辨率和焦距有关，需要调试标定。
#define UPOF_PIXELPDEG_Y    160.0f       //每1角度对应的像素个数，与分辨率和焦距有关，需要调试标定。
#define UPOF_CMPPIXEL_X     0.00012f     //每像素对应的地面距离，与焦距和高度有关，需要调试标定。
#define UPOF_CMPPIXEL_Y     0.00012f     //每像素对应的地面距离，与焦距和高度有关，需要调试标定。
#define FUS_KP              2.0f         //互补滤波比例系数
#define FUS_KI              1.0f         //互补滤波积分系数
#define UPOF_UP_DW          0            //0:朝下；1：朝上
#define OBJREF_HEIGHT_CM    280          //参照物高度，厘米;光流朝上才有用。
static u8 mode;
struct
{
	u8 of_qua;
	u16 of_alt;
	u16 valid_of_alt_cm;
	
}jsdata;

/**********************************************************************************************************
*函 数 名: Ano_OF_DataAnl
*功能说明: 匿名光流数据解析
*参    数: 原始数据，数据长度
*返 回 值: 无
**********************************************************************************************************/
OF_Data_1 raw_OF_data;
OF_Data_2 OF_data;
uint8_t		OF_STATE,OF_QUALITY;
int8_t		OF_DX,OF_DY;
int16_t		OF_DX2,OF_DY2,OF_DX2FIX,OF_DY2FIX;
uint16_t	OF_ALT,OF_ALT2;
int16_t		OF_GYR_X,OF_GYR_Y,OF_GYR_Z;
int16_t		OF_GYR_X2,OF_GYR_Y2,OF_GYR_Z2;
int16_t		OF_ACC_X,OF_ACC_Y,OF_ACC_Z;
int16_t		OF_ACC_X2,OF_ACC_Y2,OF_ACC_Z2;
float		OF_ATT_ROL,OF_ATT_PIT,OF_ATT_YAW;
float		OF_ATT_S1,OF_ATT_S2,OF_ATT_S3,OF_ATT_S4;
volatile u8 of_check_f[2];
/*
OF_STATE :
0bit: 1-高度有效；0-高度无效
1bit: 1-光流有效；0-光流无效
2bit: 1-高度融合有效；0-高度融合无效
3bit: 1-光流融合有效；0-光流融合无效
4:0
7bit: 1
*/

void Ano_OF_DataAnl(uint8_t *data_buf,uint8_t num)/*匿名高度数据在激光函数Bsp_laser.c*/
{
	     //v3.2
    u8 check_sum1 = 0,check_sum2 = 0;
    if(*(data_buf+3) != (num-6))    //判断数据长度是否正确
        return;
    for(u8 i=0; i<num-2; i++)
    {
    check_sum1 += *(data_buf+i);
        check_sum2 += check_sum1;
    }
    if((check_sum1 != *(data_buf+num-2)) || (check_sum2 != *(data_buf+num-1)))    //判断sum校验
        return;    
    
    if(*(data_buf+2)==0X51)//光流信息
    {
        if(*(data_buf+4)==0)//原始光流信息
        {
            raw_OF_data.state = *(data_buf+5);
            raw_OF_data.dx = *(data_buf+6);
            raw_OF_data.dy = *(data_buf+7);
            raw_OF_data.quality = *(data_buf+8);
            mode = 1;
            of_check_f[0] = 1;
        }
        else if(*(data_buf+4)==2)//惯导融合后光流信息
        {
            OF_data.state = *(data_buf+5);
            OF_data.dx = *((s16*)(data_buf+6)) ;
            OF_data.dy = *((s16*)(data_buf+8)) ;
            OF_data.dxfix = *((s16*)(data_buf+10)) ;
            OF_data.dyfix = *((s16*)(data_buf+12)) ;
            OF_data.quality = *(data_buf+18);
            mode = 2;
            of_check_f[0] = 1;
        }
    }
	
	
//	/*static u8 OF_STATE,OF_QUALITY;
//	static s8 OF_DX,OF_DY;*/
//	u8 sum = 0;
//	for(u8 i=0;i<(num-1);i++)
//		sum += *(data_buf+i);
//	if(!(sum==*(data_buf+num-1)))		return;		
//	
//	if(*(data_buf+3)==0X51)//光流信息
//	{
//		if(*(data_buf+5)==0)//原始光流信息
//		{
//			raw_OF_data.state = *(data_buf+6);
//			raw_OF_data.dx = *(data_buf+7);
//			raw_OF_data.dy = *(data_buf+8);
//			raw_OF_data.quality	= *(data_buf+9);
//			mode=1;
//			of_check_f[0]=1;
//		}
//		else if(*(data_buf+5)==1)//融合后光流信息
//		{
//			OF_data.state	= *(data_buf+6);
//			OF_data.dx = (int16_t)(*(data_buf+7)<<8)|*(data_buf+8) ;
//			OF_data.dy = (int16_t)(*(data_buf+9)<<8)|*(data_buf+10) ;
//			OF_data.dxfix	= (int16_t)(*(data_buf+11)<<8)|*(data_buf+12) ;
//			OF_data.dyfix	= (int16_t)(*(data_buf+13)<<8)|*(data_buf+14) ;
//			OF_data.quality = *(data_buf+19);
//			mode=2;
//			of_check_f[0]=1;
////			ANO_DT_SendStrVal("X", OF_data.dxfix);
////			ANO_DT_SendStrVal("Y", OF_data.dyfix);			
//		}
//	}


	Ano_Laser_DataAnl(data_buf, num);
}

/**********************************************************************************************************
*函 数 名: AnoOF_Check
*功能说明: 匿名光流检查数据
*参    数: 原始数据，数据长度
*返 回 值: 无
**********************************************************************************************************/
static u16 of_check_cnt[2] = { 10000,10000 };
void AnoOF_Check(u8 dT_ms)
{
	for(u8 i=0;i<2;i++)
	{
		if(of_check_f[i] == 0 )
		{
			if(of_check_cnt[i]<10000)
			{
				of_check_cnt[i] += dT_ms;	
			}
		}
		else
		{
			of_check_cnt[i] = 0;
		}
		of_check_f[i] = 0;
	}
	if(of_check_cnt[0] > 1000 || of_check_cnt[1] > 1000)       //of_check_cnt[0]是为了检测匿名光流数据,of_check_cnt[1]是为了检测匿名激光数据
	{
		Set_Ano_OF_State(0);
	}
	else
	{
		Set_Ano_OF_State(1);          //匿名光流及激光数据完整，将匿名光流状态置位
	}
}
/**********************************************************************************************************
*函 数 名: Get_Raw_OF_Data
*功能说明: 获取匿名原始光流数据
*形    参: 无
*返 回 值: 原始光流数据
**********************************************************************************************************/
OF_Data_1* Get_Ano_Raw_OF_Data(void)
{
	return &raw_OF_data;
}
/**********************************************************************************************************
*函 数 名: Get_OF_Data
*功能说明: 获取匿名融合光流数据
*形    参: 无
*返 回 值: 融合光流数据
**********************************************************************************************************/
OF_Data_2* Get_Ano_OF_Data(void)
{
	return &OF_data;
}
/**********************************************************************************************************
*函 数 名: Judge_OF_Task
*功能说明: 判断光流及高度数据是否有效
*形    参: 调用函数的周期
*返 回 值: 无
**********************************************************************************************************/
_of_real_data_st of_real_data;
u16 of_quality_delay,of_alt_delay;
u8 of_quality_ok,of_alt_ok;
void Judge_OF_Task(u8 dT_ms)
{
	//光流模块
	if(Get_OF_State() || Get_Ano_OF_State())   //任一光流及激光模块数据完整及有效
	{
		if(Get_OF_type() == 1)//接匿名光流
		{
			if(mode==1) jsdata.of_qua = raw_OF_data.quality;
			if(mode==2) jsdata.of_qua = OF_data.quality;
			jsdata.of_alt = Get_Ano_Laser_height()->alt1;
		}
		else if(Get_OF_type() == 2)//优象光流有效
		{
			jsdata.of_qua = of_real_data.quality;
			jsdata.of_alt = Get_Laser_height();
		}
		
		if(jsdata.of_qua>50 )    //|| flag.flying == 0) //光流质量大于50 /*或者在飞行之前*/，认为光流可用，判定可用延迟时间为1秒
		{
			if(of_quality_delay<500)
			{
				of_quality_delay += dT_ms;
			}
			else
			{
				of_quality_ok = 1;
			}
		}
		else
		{
			of_quality_delay =0;
			of_quality_ok = 0;
		}
		
		//光流高度600cm内有效
		if(jsdata.of_alt<600)
		{
			if(Get_OF_type() == 1)Set_Ano_TOF_Valid(1);//匿名激光有效
			if(Get_OF_type() == 2) Set_TOF_Valid(1);//优象激光有效
			jsdata.valid_of_alt_cm = jsdata.of_alt;
			//延时1.5秒判断激光高度是否有效
			if(of_alt_delay<1500)
			{
				of_alt_delay += dT_ms;			
			}
			else
			{
				//判定高度有效
				of_alt_ok = 1;
			}
		}
		else
		{
			Set_Ano_TOF_Valid(0);//匿名激光失效
			Set_TOF_Valid(0);//优象激光失效
			if(of_alt_delay>0)
			{
				of_alt_delay -= dT_ms;	
			}
			else
			{
				//判定高度无效
				of_alt_ok = 0;
			}				
		}
		
		if(Get_Flight_Mode()==LOC_HOLD)
		{		
			if(of_alt_ok && of_quality_ok)
			{
				Set_OF_ON(1); //光流模块打开，供位置环使用
			}
			else
			{
				Set_OF_ON(0);
			}
		}
		else
		{
			Set_Ano_TOF_Valid(0);//匿名激光失效     两个失效函数存疑
			Set_TOF_Valid(0);//优象激光失效
			Set_OF_ON(0); //光流模块关闭
		}	
	}
	else
	{
		Set_Ano_TOF_Valid(0);//匿名激光失效
		Set_TOF_Valid(0);//优象激光失效
		Set_OF_ON(0);//光流模块关闭，不被位置环使用
	}
/*	
	//激光模块
	if(sens_hd_check.tof_ok )//Get_TOFstatus()
	{
		if(0)//(Laser_height_mm<1900)
		{
			switchs.tof_on = 1;
		}
		else
		{
			switchs.tof_on = 0;
		}
	}
	else
	{
		switchs.tof_on = 0;
	}
	
	//GPS	
	
	
	//UWB
	if(uwb_data.online && flag.flight_mode == LOC_HOLD)
	{
		switchs.uwb_on = 1;
	}
	else
	{
		switchs.uwb_on = 0;
	}
	
	
	//OPMV
	if(opmv.offline==0 && flag.flight_mode == LOC_HOLD)
	{
		switchs.opmv_on = 1;
	}
	else
	{
		switchs.opmv_on = 0;
	}	
	*/
}
/**********************************************************************************************************
*函 数 名: OF_INS_Get
*功能说明: 光流惯性数据获取
*参    数: 周期时间(s，形参)，x轴每秒弧度，y轴每秒弧度，地理x加速度(cmpss)，地理y加速度(cmpss)
*返 回 值: 无
**********************************************************************************************************/
static float of_rot_d_degs[2];
static void OF_INS_Get(float *dT_s,float rad_ps_x,float rad_ps_y,float acc_wx,float acc_wy)
{
	static float rad_ps_lpf[2];
	//低通滤波
	LPF_1_(5.0f,*dT_s,rad_ps_x,rad_ps_lpf[0]);
	LPF_1_(5.0f,*dT_s,rad_ps_y,rad_ps_lpf[1]);
	of_rot_d_degs[0] = rad_ps_lpf[0] *DEG_PER_RAD ;     //获取X方向及Y方向的角速度
	of_rot_d_degs[1] = rad_ps_lpf[1] *DEG_PER_RAD ;
	//低通滤波
	LPF_1_(5.0f,*dT_s,acc_wx,of_real_data.gnd_acc_est_w[X]);
	LPF_1_(5.0f,*dT_s,acc_wy,of_real_data.gnd_acc_est_w[Y]);
	for(u8 i = 0;i<2;i++)
	{

		of_real_data.gnd_vel_est_w[i] += of_real_data.gnd_acc_est_w[i] *(*dT_s);   //对无人机的惯性速度进行估计

	}
	
}
/**********************************************************************************************************
*函 数 名: ANO_OF_Data_Get
*功能说明: 优像光流数据获取
*参    数: 周期时间(s，形参),光流数据缓存（形参）
*返 回 值: 无
**********************************************************************************************************/
_of_data_st of_data;
static void ANO_OF_Data_Get(float *dT_s,u8 *of_data_buf)
{
	static float offline_delay_time_s;
	u8 XOR = 0;
	if(of_buf_update_flag != Get_BUF_UPDATE_CNT())
	{
		of_buf_update_flag = Get_BUF_UPDATE_CNT();
		XOR = of_data_buf[2];
		for(u8 i = 3;i<12;i++)
		{
			XOR ^= of_data_buf[i];
		}
		if(XOR == of_data_buf[12])
		{
			of_data.updata ++;
			of_data.valid = of_data_buf[10];
			if(of_data.valid != 0xf5)
			{
				of_data.flow_x_integral = of_data.flow_y_integral = 0;
			}
			else
			{	
				of_data.flow_x_integral = (s16)(of_data_buf[4]|(of_data_buf[5]<<8)); //X像素点累计时间的累计位移
				of_data.flow_y_integral = (s16)(of_data_buf[2]|(of_data_buf[3]<<8)); //Y像素点累计时间的累计位移
			}				
			of_data.it_ms = ((u16)(of_data_buf[6]|(of_data_buf[7]<<8)))/1000;  //上次发送数据到本次的间隔时间（单位:us）
		}
		offline_delay_time_s = 0;
		of_data.online = 1;
	}
	else
	{
		if(offline_delay_time_s<1.0f)     //置位掉线标志位前等待1s
		{
			offline_delay_time_s += *dT_s;
		}
		else        //掉线
		{
			of_data.online = 0;
		}
	}
}
/**********************************************************************************************************
*函 数 名: ANO_OF_Decouple_Fusion
*功能说明: 优像光流解耦合
*参    数: 周期时间(形参ms)
*返 回 值: 无
*备    注: 建议20ms调用一次
**********************************************************************************************************/
static float of_fus_err[2],of_fus_err_i[2]; //融合误差以及融合累计误差
static void ANO_OF_Decouple_Fusion(u8 *dT_ms)
{

	if(of_data.valid != 0xf5)
	{
		of_real_data.of_vel[X] = of_real_data.of_vel[Y] = 0;
		if(of_real_data.quality>=5)
		{
			of_real_data.quality -= 5;
		}
	}
	else
	{
		if(UPOF_UP_DW==0)  //0指光流模块朝下
		{
			of_real_data.of_vel[X] = (1000/of_data.it_ms *of_data.flow_x_integral + UPOF_PIXELPDEG_X *of_rot_d_degs[Y] );  //利用飞机的姿态对光流速度数据进行修正
			of_real_data.of_vel[Y] = (1000/of_data.it_ms *of_data.flow_y_integral - UPOF_PIXELPDEG_Y *of_rot_d_degs[X] );
		}
		else
		{
			of_real_data.of_vel[X] = -(1000/of_data.it_ms *of_data.flow_x_integral + UPOF_PIXELPDEG_X *of_rot_d_degs[Y] );
			of_real_data.of_vel[Y] =  (1000/of_data.it_ms *of_data.flow_y_integral + UPOF_PIXELPDEG_Y *of_rot_d_degs[X] );		
		}
		if(of_real_data.quality<=250)
		{
			of_real_data.quality += 5;
		}			
	}
	
	float dT_s = (*dT_ms)*1e-3f;
	u16 ref_height_cm=Get_Laser_height();
	if(UPOF_UP_DW==0)
	{
		of_real_data.of_ref_height = LIMIT(ref_height_cm,20,500);//限制到20cm-500cm
	}
	else
	{
		of_real_data.of_ref_height = LIMIT((OBJREF_HEIGHT_CM - ref_height_cm),20,500);//限制到20cm-500cm
	}
	//地面物体速度=每像素对应的地面距离*一秒钟移动的像素数量*高度
	of_real_data.gnd_vel_obs_h[X] = UPOF_CMPPIXEL_X *of_real_data.of_vel[X] *of_real_data.of_ref_height;
	of_real_data.gnd_vel_obs_h[Y] = UPOF_CMPPIXEL_Y *of_real_data.of_vel[Y] *of_real_data.of_ref_height;

	h2w_2d_trans(of_real_data.gnd_vel_obs_h,Get_IMU_Data()->hx_vec,of_real_data.gnd_vel_obs_w);
	
	
	switch(of_real_data.state)
	{
		case 0:    //初始化
		{
			of_real_data.state = 1;
			for(u8 i = 0;i<2;i++)
			{	
				of_real_data.gnd_vel_est_w[i] = 0;
				of_fus_err_i[i] = 0;
		
			}			
		}
		break;
		case 1:   //正常PI互补融合
		{
			//融合修正部分（PI互补融合）
			//原始值无效时不修正
			if(of_data.valid == 0xf5)
			{
				for(u8 i =0;i<2;i++)
				{				
					of_fus_err[i] = of_real_data.gnd_vel_obs_w[i] - of_real_data.gnd_vel_est_w[i];
					of_fus_err_i[i] += FUS_KI *of_fus_err[i] *dT_s;
					of_fus_err_i[i] = LIMIT(of_fus_err_i[i],-100,100);
					of_real_data.gnd_vel_est_w[i] += (of_fus_err[i] *FUS_KP + of_fus_err_i[i]) *dT_s;
				}
			}
			w2h_2d_trans(of_real_data.gnd_vel_est_w,Get_IMU_Data()->hx_vec,of_real_data.gnd_vel_est_h);
		}
		break;
		case 2:  //需要校准
		{
			of_real_data.state = 1;
			for(u8 i = 0;i<2;i++)
			{	
				of_real_data.gnd_vel_est_w[i] = 0;
				of_fus_err_i[i] = 0;
			}			
		}
		break;
	}
}
 
/**********************************************************************************************************
*函 数 名: OF_State
*功能说明: 优像光流状态处理
*参    数: 无
*返 回 值: 无
**********************************************************************************************************/
static void OF_State()
{
	if(Get_IMU_Para()->G_reset)   //加速度校准标志位置位或者质量不够时，不进行光流数据的互补融合
	{
		if(of_real_data.state == 1)
		{
			of_real_data.state = 0;
		}
	}
	else
	{
		if(of_real_data.quality<100)
		{
			of_real_data.state = 0;
		}
		else if(of_real_data.quality>200)
		{
			of_real_data.state = 1;
		}
	}
	if(of_data.online && Get_LASER_LINKOK() == 1)  //优像光流及激光数据完整，将优像光流标志位置为开启
	{
		Set_OF_State(1);
	}
	else
	{
		Set_OF_State(0);
	}
}
/**********************************************************************************************************
*函 数 名: Get_Raw_OF_Data
*功能说明: 获取匿名光流数据
*形    参: 无
*返 回 值: 原始光流数据
**********************************************************************************************************/
_of_real_data_st* Get_OF_Data(void)
{
	return &of_real_data;
}
