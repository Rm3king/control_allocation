#ifndef _MOTOR_H_
#define _MOTOR_H_

#include "main.h"
typedef struct
{
	s32 val_rol;
	s32 val_pit;
	s32 val_yaw; 
	s32 val_thr;
} _motor_st;

enum
{
	Motor_ROL=0,
	Motor_PIT,
	Motor_YAW,
	Motor_THR,
};

enum
{
	m1=0,
	m2,
	m3,
	m4,
	MOTORSUM,
};

void Set_Motor(s32 value,u8 choice);
s32 Get_Motor(u8 choice);
s32 Get_Motor_CN(u8 choice);
void Motor_Ctrl_Task(u8 dT_ms);     //建议2ms调用一次
#endif