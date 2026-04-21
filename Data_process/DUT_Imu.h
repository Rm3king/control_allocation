#ifndef _DUT_IMU_H_
#define _DUT_IMU_H_

#include "DUT_Data.h"
#include "Drv_icm20602.h"
#include "DUT_Math.h"

//世界坐标平面XY转平面航向坐标XY
void w2h_2d_trans(float w[VEC_XYZ],float ref_ax[VEC_XYZ],float h[VEC_XYZ]);
//平面航向坐标XY转世界坐标平面XY
void h2w_2d_trans(float h[VEC_XYZ],float ref_ax[VEC_XYZ],float w[VEC_XYZ]);
void a2w_3d_trans(float a[VEC_XYZ],float w[VEC_XYZ]);
void IMU_update(float dT,float gyr_X,float gyr_Y,float gyr_Z, float acc_X,float acc_Y,float acc_Z);
void calculate_RPY(void);  //将变换矩阵转化为欧拉角，单位为度
void Mag_fusion(float dT, u8 flag);

typedef struct
{
	float w;//q0;
	float x;//q1;
	float y;//q2;
	float z;//q3; wxyz为姿态对应的四元数

	float x_vec[VEC_XYZ];//旋转矩阵第一行的数据
	float y_vec[VEC_XYZ];//旋转矩阵第二行的数据
	float z_vec[VEC_XYZ];//旋转矩阵第三行的数据
	float hx_vec[VEC_XYZ];//世界系与机体系水平坐标的相互转化系数，转化过程有两个函数，此变量的数据由旋转矩阵得到


	float a_acc[VEC_XYZ];//机体坐标系下飞机的运动加速度
	float w_acc[VEC_XYZ];//世界坐标系北西天下飞机的运动加速度
	float h_acc[VEC_XYZ];//世界系水平方向的运动加速度值

	
	float w_mag[VEC_XYZ];//世界系水平方向磁力计数据
	
	float gacc_deadzone[VEC_XYZ];//没有用的变量

	
	float obs_acc_w[VEC_XYZ];//始终为0
	float obs_acc_a[VEC_XYZ];//也始终为0
	float gra_acc[VEC_XYZ];//就是加速度计处理后的数据
	
	float est_acc_a[VEC_XYZ];//没有使用过的变量
	float est_acc_h[VEC_XYZ]; //没有使用过的变量
	float est_acc_w[VEC_XYZ]; //没有使用过的变量
	
	float est_speed_h[VEC_XYZ]; //没有使用过的变量
	float est_speed_w[VEC_XYZ]; //没有使用过的变量

	float rol;//解算完成的横滚角
	float pit;//解算完成的俯仰角
	float yaw;//解算完成的偏航角

} _imu_st ;

typedef struct
{
	float gkp;//加速度修正中的kp系数
	float gki;//加速度修正中的ki系数
	
	float mkp;//磁力计修正的系数
	float drag_p;//没有使用过的变量
	
	u8 G_reset;//加速度校准重置标志位，为1时加大系数快速修正，为0时正常修正
	u8 M_reset;//磁力计校准重置标志位，为1时加大系数快速修正，为0时正常修正
	
	u8 G_fix_en;//加速度修正使能，始终为1
	u8 M_fix_en;//磁力计修正使能，始终为1
	
	u8 obs_en;//始终为0	
}_imu_state_st;

_imu_st *Get_IMU_Data(void);
_imu_state_st *Get_IMU_Para(void);


#endif

