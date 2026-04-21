#ifndef _BSP_OF_H_
#define _BSP_OF_H_


#include "main.h"

/*优象光流初始化*/
u8 Drv_OFInit(void);
/*优象光流数据获取*/
void OFGetByte(uint8_t data);
uint8_t Get_BUF_UPDATE_CNT(void);
/*匿名光流数据获取*/
void AnoOF_GetOneByte(uint8_t data);







#endif

