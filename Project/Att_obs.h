#ifndef __ATT_OBS_H
#define __ATT_OBS_H
#include "Ano_Math.h"
//输出三力矩
typedef struct
{
	float T_obs_roll;
	float T_obs_pitch;
	float T_obs_yaw;
}_obs_t;

extern _obs_t obs_T;//输出三轴扰动转矩

extern void attitude_obs(float t1_dT_s);
	
#endif
