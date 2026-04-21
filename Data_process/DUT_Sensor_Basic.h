#ifndef __DUT_SENSOR_BASIC_H
#define __DUT_SENSOR_BASIC_H

//==引用
#include "main.h"
#include "DUT_Data.h"//传感器公共变量与相关标志位DUT_FcData.h

//==定义
//#define OFFSET_AV_NUM 50
//#define GRAVITY_ACC_PN16G    2048
//#define RANGE_PN2000_TO_RAD  0.001065f
//#define RANGE_PN16G_TO_CMSS  0.4790f


#define OFFSET_AV_NUM    50    //计算偏移量取50次的平均值，使用了3次，分别是计算陀螺仪、加速度计和z方向的加速度的偏移量
#define GRAVITY_ACC_PN16G    2048
//原始数据为16为有符号数据，±16g对应-32768到32768，该系数为从原始数据到以g为单位的加速度数据的系数，也是原始数据中重力加速度的值
//计算公式：32768/16
#define RANGE_PN2000_TO_RAD  0.001065f//原始数据为16位有符号数据，±2000度/s，对应-32768到32768，该系数为原始数据转化为弧度每秒的系数，
//计算公式：2000*π/180/32768
#define RANGE_PN16G_TO_CMSS  0.4790f//原始数据为16位有符号数据，±16G对应-32768到32768，该系数为从原始数据转化为cm/ss的系数，
//计算公式：16*9.8*100/32768



////==数据声明
//typedef struct
//{
//	float center_pos_cm[VEC_XYZ];
//	float gyro_rad[VEC_XYZ];
//	float gyro_rad_old[VEC_XYZ];
//	float gyro_rad_acc[VEC_XYZ];
//	float linear_acc[VEC_XYZ];
//}_center_pos_st;
//extern _center_pos_st center_pos;

//typedef struct
//{
//	float center_pos_cm[VEC_XYZ];//xyz轴重心偏移的值，默认为0，即把加速度计放在重心处
//	float gyro_rad[VEC_XYZ];//单位为弧度每秒的测量结果
//	float gyro_rad_old[VEC_XYZ];//上一次的测量结果
//	float gyro_rad_acc[VEC_XYZ];//通过两次角速度的微分求角加速度
//	float linear_acc[VEC_XYZ];//通过角加速度和xyz轴重心的偏移来消除旋转对加速度计的干扰
//}_center_pos_st;
//extern _center_pos_st center_pos;//用于存储修正之后的加速度计的结果

//typedef struct
//{
//  u8 surface_CALIBRATE;
//	float surface_vec[VEC_XYZ];
//	float surface_unitvec[VEC_XYZ];
//	
//}_sensor_rotate_st;
//extern _sensor_rotate_st sensor_rot ;  //本结构体在代码中没有使用过

//typedef struct 
//{
//	u8 acc_CALIBRATE;
//	u8 gyr_CALIBRATE;
//	u8 acc_z_auto_CALIBRATE;
//	
//	s16 Acc_Original[VEC_XYZ];
//	s16 Gyro_Original[VEC_XYZ];
//	
//	s16 Acc[VEC_XYZ];
//	s32 Acc_cmss[VEC_XYZ];
//	float Gyro[VEC_XYZ];
//	float Gyro_deg[VEC_XYZ];
//	float Gyro_rad[VEC_XYZ];

//	s16 Tempreature;
//	float Tempreature_C;
//	
//}_sensor_st;//__attribute__((packed)) 

//extern _sensor_st sensor;


typedef struct 
{
	u8 acc_CALIBRATE;//加速度校准标志位，置1表示正在校准
	u8 gyr_CALIBRATE;//陀螺仪校准标志位，置1表示正在校准
	u8 acc_z_auto_CALIBRATE;//z轴模长校准标志位，置1表示正在校准
	s16 Acc_Original[VEC_XYZ];//加速度计原始数据
	s16 Gyro_Original[VEC_XYZ];//陀螺仪原始数据
	s16 Acc[VEC_XYZ];//校准后的加速度计数据
	s32 Acc_cmss[VEC_XYZ];//校准后加速度计数据，单位位cm/ss
	float Gyro[VEC_XYZ];  //校准后的陀螺仪数据
	float Gyro_deg[VEC_XYZ];//校准后的陀螺仪数据，单位为角度/s
	float Gyro_rad[VEC_XYZ];//校准后的陀螺仪数据，单位为弧度/s
	s16 Tempreature;//icm20602中读取的原始温度值
	float Tempreature_C;//icm20602中读取的温度值转换摄氏度的结果，计算公式：sensor.Tempreature_C = sensor.Tempreature/326.8f + 25 
	
	s16 Mag_Original[VEC_XYZ];//磁力计计原始数据  DD
	float baro_Original;//气压计原始数据,没有用到  DD
	float baro_Tempreature;//气压计原始数据  DD
	s32 baro_height;//气压计原始数据  DD
}_sensor_st; 
extern _sensor_st sensor;



//==函数声明

//static
void Center_Pos_Set(void);

//public
void IMU_Data_Prepare(u8 dT_ms);
void Sensor_Basic_Init(void);

enum ORIENTATION_STATUS
{
    ORIENTATION_UP,//0
    ORIENTATION_DOWN,
    ORIENTATION_LEFT,
    ORIENTATION_RIGHT,
    ORIENTATION_FRONT,
    ORIENTATION_BACK,//5
};

enum ORIENTATION_STATUS GetImuOrientation(void);
void ImuOrientationDetect(void);



#endif
