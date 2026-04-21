#ifndef _DRV_LASER_H_
#define _DRV_LASER_H_

#include "DUT_Math.h"
#include "DUT_Data.h"
typedef struct
{
	u16 alt1;    //原始高度数据
	u16 alt2;    //融合高度数据
} ALT;
void Ano_Laser_DataAnl(uint8_t *data_buf,uint8_t num);
ALT* Get_Ano_Laser_height(void);
u8 Drv_Laser_Init(void);
void Drv_Laser_ProcessOneByte(u8 data);
u16 Get_Laser_height(void);
u8 Get_LASER_LINKOK(void);
#endif
