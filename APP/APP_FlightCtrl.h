#ifndef _APP_FlightCTRL_H_
#define _APP_FlightCTRL_H_

#include "main.h"
#include "DUT_Data.h"


typedef struct
{
	s16 alt_ctrl_speed_set;
	float speed_set_h[VEC_XYZ];	
	float speed_set_h_cms[VEC_XYZ];
	
	float speed_set_h_norm[VEC_XYZ];
	float speed_set_h_norm_lpf[VEC_XYZ];
	
}_flight_state_st;
extern _flight_state_st fs;


void Flight_State_Task(u8,s16 *CH_N);

void Flight_Mode_Set(u8 dT_ms);




#endif