#ifndef __LOC_OBS_H
#define __LOC_OBS_H
#include "APP_Scheduler.h"
#include "bsp_test.h"
#include "DUT_Imu.h"
#include "IMU_heating.h"
#include "DUT_LED.h"
#include "DUT_RC.h"
#include "DUT_Icm.h"
#include "Data_Mag.h"
#include "Drv_icm20602.h"
#include "DUT_Sensor_Basic.h"
#include "Alt_Ctrl.h"
#include "Loc_Ctrl.h"
#include "Data_of.h"
#include "APP_Power.h"
#include "APP_FlightCtrl.h"
#include "Motor.h"
#include "Att_Ctrl.h"
#include "APP_OLED.h"
#include "User_control.h"

#include "Obs_Att.h"

//输出三估计扰动力
typedef struct
{
	float F_obs_x;
	float F_obs_y;
	float F_obs_z;
}_obs_f;

//输出观测速度
typedef struct
{
	float obs_Vx;
	float obs_Vy;
	float obs_Vz;
}_obs_v;

extern _output_Force F_out;
extern void location_obs(u8 nms_Call);

extern float sin_att_rad_rol, sin_att_rad_pit, sin_att_rad_yaw;
extern float cos_att_rad_rol, cos_att_rad_pit, cos_att_rad_yaw;

extern float Vx;//速度
extern float Vy;//速度
extern float Vz;//
#endif
