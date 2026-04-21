#ifndef _DATA_ICM_H_
#define _DATA_ICM_H_

#include "DUT_Data.h"
//#include "sys_base.h"
//#include "sysconfig.h"



//typedef struct
//{
//	s16 Acc_Original[VEC_XYZ];
//	s16 Gyro_Original[VEC_XYZ];
//	u8 acc_z_auto_CALIBRATE;
//	
//	s16 Acc[VEC_XYZ];
//	s32 Acc_cmss[VEC_XYZ];
//	float Gyro[VEC_XYZ];
//	float Gyro_deg[VEC_XYZ];
//	float Gyro_rad[VEC_XYZ];

//	s16 Tempreature;
//	float Tempreature_C;
//}_icm_st;
typedef struct
{
	float center_pos_cm[VEC_XYZ];
	float gyro_rad[VEC_XYZ];
	float gyro_rad_old[VEC_XYZ];
	float gyro_rad_acc[VEC_XYZ];
	float linear_acc[VEC_XYZ];
}_center_pos_st;


#define OFFSET_CNT 200
#define GYR_ACC_FILTER 0.25f //陀螺仪加速度计滤波系数
#define RANGE_PN2000_TO_RAD  0.001065f//原始数据为16位有符号数据，±2000度/s，对应-32768到32768，该系数为原始数据转化为弧度每秒的系数，
//计算公式：2000*π/180/32768
#define RANGE_PN16G_TO_CMSS  0.4790f//原始数据为16位有符号数据，±16G对应-32768到32768，该系数为从原始数据转化为cm/ss的系数，
//计算公式：16*9.8*100/32768
#define RANGE_PN16G_TO_G  0.0004790f//原始数据为16位有符号数据，±16G对应-32768到32768，该系数为从原始数据转化为单位为g的系数，
//计算公式：16*9.8*100/32768/1000

void motionless_check(u8 call_nms); //静止检测函数，用于偏移校准
void PlaceStausCheck(void);
void IMU_Data_Offset(u8 type);//传感器偏移函数(减去偏移量)
void IMU_Data_Filter(u8 call_nms);//传感器偏移函数(减去偏移量)

void ACC_Offset_CALI(void);//加速度零偏校正标志位置位
void GYRO_Offset_CALI(void);//陀螺仪零偏校正标志位置位

void AccCalibration(void);//加速度计校准
void GyroCalibration(void);//陀螺仪校准;

float Get_IMU_Dat(u8 type,u8 XYZ);
float Get_IMU_Prepare_Dat(u8 type,u8 XYZ); //获取减去偏移与滤波完之后的用于姿态结算的加速度与陀螺仪值
void Set_ACC_GYR_OFFSET(float ACC_OFFSET,float ACC_GAIN,float GYR_OFFSET,u8 XYZ);

u8 Get_GYRO_Offset_flag(void);
u8 Get_ACC_Offset_flag(void);
#endif