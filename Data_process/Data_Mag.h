#ifndef _DATA_MAG_H_
#define _DATA_MAG_H_

#include "main.h"

void MagCalibration(u8 nms_Call);
float Get_MAG_Prepare_Dat(u8 XYZ);
void Mag_sensor_Get(void);
u8 Get_MAG_Offset_flag(void);
void Set_MAG_OFFSET(float MAG_OFFSET,float MAG_SCALE,u8 XYZ);
void MAG_Offset_CALI(void);

#endif