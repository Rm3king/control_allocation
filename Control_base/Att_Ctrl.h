#ifndef _ATT_CTRL_H_
#define _ATT_CTRL_H_

#include "main.h"


#define m 1.518f         //无人机质量
#define g 9.80665f        //重力加速
#define Ix  0.017424f
#define Iy  0.010590f  //0.008959f  10590062.84
#define Iz  0.026934f
#define Dx 0.00242f
#define Dy 0.00316f
#define Dz 0.0056f

#define pi  3.1415926f
#define deg2rad  0.0174233f
#define rad2deg  57.29578f


//输入期望姿态
typedef struct
{
	float roll_d; //由速度环解析得到
	float pitch_d; //从遥控器或其他任务获取
	float yaw_d; //从遥控器或其他任务获取
}_input_Att;

//输出三力矩
typedef struct
{
	float T_roll;
	float T_pitch;
	float T_yaw;
}_output_t_eta;

//输出三力矩
typedef struct
{
	float T_x;
	float T_y;
	float T_z;
}_output_t_b;


void Attitude_controller(float dT_s,s16 *CH_N);
void Att1_PID_Init();
void Att2_PID_Init();
void Att2_Ctrl(float dT_s,s16 *CH_N);
void Att1_Ctrl(float dT_s);


#endif