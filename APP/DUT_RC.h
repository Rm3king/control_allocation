#ifndef _RC_H_
#define _RC_H_

#include <stdint.h>
#include "main.h"


void RC_APP_task(u8 nms_Call);
void RC_CH_watch_dog_Clear(uint8_t channel);
s16* Get_APP_RC_CH();
u8 Get_RC_chn_en_bit();

//摇杆触发值，摇杆值范围为+-500，超过300属于触发范围
#define UN_YAW_VALUE  300
#define UN_THR_VALUE  300
#define UN_PIT_VALUE  300
#define UN_ROL_VALUE  300


#endif