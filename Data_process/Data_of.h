#ifndef _DATA_OF_H_
#define _DATA_OF_H_

#include "DUT_Math.h"
#include "DUT_Data.h"

typedef struct
{
	u8 state;
	u8 quality;
	s8 dx;
	s8 dy;
} OF_Data_1;

typedef struct
{
	u8 state;
	u8 quality;
	s16 dx;
	s16 dy;
	s16 dxfix;
	s16 dyfix;
} OF_Data_2;

typedef struct
{
	u8 updata;
	u8 online;
	s16 flow_x_integral;  //X像素点累计时间的累计位移
	s16 flow_y_integral;	//Y像素点累计时间的累计位移
	
	u16 it_ms;   //上次发送数据到本次的间隔时间（单位:us）
	u8 valid;   //0xf5:有效  else:无效
	
}_of_data_st;

typedef struct
{
	u8 state;  //0:init,1:normal,2:cali
	u8 quality;

	float of_ref_height;
	float of_vel[2];
	
	float gnd_vel_obs_h[2];  //经过PI互补融合地面物体的速度
	float gnd_vel_obs_w[2];
	
	float gnd_acc_est_w[2];
	float gnd_vel_est_w[2];   //利用惯性数据预测的速度
	float gnd_vel_est_h[2];
} _of_real_data_st;
void Judge_OF_Task(u8 dT_ms);
void AnoOF_Check(u8 dT_ms);
void Ano_OF_DataAnl(uint8_t *data_buf,uint8_t num);
OF_Data_1* Get_Ano_Raw_OF_Data(void);
OF_Data_2* Get_Ano_OF_Data(void);
_of_real_data_st* Get_OF_Data(void);


#endif