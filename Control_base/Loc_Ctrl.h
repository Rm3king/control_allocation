#ifndef _LOC_CTRL_H_
#define _LOC_CTRL_H_

#include "Alt_Ctrl.h"

void WCXY_Acc_Get_Task(void);  //最小周期
enum
{
	OF=1,
	GPS,
};

//中间力解算结果
typedef struct
{
	volatile float Fx_d;
	volatile float Fy_d;
	volatile float Fz_d;
	
}_inter_Force;

//输出合力
typedef struct
{
	volatile float Fx_b;
	volatile float Fz_b;
}_output_Force;

//输入速度
typedef struct
{
	volatile float Vx_d;
	volatile float Vy_d;
	volatile float Vz_d;
}_input_Vel;

void Velocity_controler(u16 dT_s);//需要输入执行周期
void Velocity_Decoupler(void);


PIDtype* Get_Loc1_Data(u8 choice);
float Get_Loc1_Out(u8 choice);

//void Loc1_PID_Init();

void Loc1_Ctrl(u16 dT_ms);
//s32 Get_ref_tof_height(void);
//s32 Get_ref_height_used(void);
#endif