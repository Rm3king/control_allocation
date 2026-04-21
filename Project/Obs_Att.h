#ifndef __ATT_OBS_H
#define __ATT_OBS_H
#include "main.h"
#include "Att_Ctrl.h"

//输出三力矩
typedef struct
{
	float T_obs_roll;
	float T_obs_pitch;
	float T_obs_yaw;
}_obs_t;

typedef struct
{
	float obs_roll;
	float obs_pitch;
	float obs_yaw;
}_obs_att;

_obs_t obs_T;//输出三轴转矩观测值





#endif
