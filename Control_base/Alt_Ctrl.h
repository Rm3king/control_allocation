#ifndef _ALT_CTRL_H_
#define _ALT_CTRL_H_

#include "main.h"
#include "DUT_Filter.h"
#include "PID.h"

void WCZ_Acc_Get_Task();  //最小周期
_fix_inte_filter_st *Get_Wcz_Spe_or_Hei(u8 choice);
void WCZ_Data_Reset();

typedef struct PID PIDtype;
PIDtype* Get_Alt1_Data(void);
PIDtype* Get_Alt2_Data(void);
s32 Get_baro_height(void);
s32 Get_ref_tof_height(void);
void Baro_Sensor_Get();

void Alt2_PID_Init();
void Alt1_PID_Init();

void Alt2_Ctrl(float dT_s);
void Alt1_Ctrl(float dT_s);

void WCZ_Fus_Task(u8 dT_ms);

#endif