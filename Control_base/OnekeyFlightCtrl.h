#ifndef _FLIGHTCTRL_H_
#define _FLIGHTCTRL_H_

#include "main.h"

#define AUTO_TAKE_OFF_KP 0.3f    //起飞速度设定比例

s16 Auto_Take_Off_Task(u8 dT_ms);
void one_key_take_off(void);
void one_key_land(void);
#endif
