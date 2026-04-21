#include "Drv_laser.h"


ALT alt;
extern volatile u8 of_check_f[2];
/**********************************************************************************************************
*函 数 名: Ano_Laser_DataAnl
*功能说明: 匿名激光模块解析
*形    参: 原始数据，数据长度
*返 回 值: 无
**********************************************************************************************************/
void Ano_Laser_DataAnl(uint8_t *data_buf,uint8_t num)
{
	  static u16 OF_ALT,OF_ALT2;        
    if(*(data_buf+2)==0X34)//高度信息
    {
        OF_ALT = *((u32*)(data_buf+7));
        alt.alt1=OF_ALT;
        of_check_f[1] = 1;
    }

	//V3.0
	
//	static u16 OF_ALT,OF_ALT2;
//	u8 sum = 0;
//	for(u8 i=0;i<(num-1);i++)
//		sum += *(data_buf+i);
//	if(!(sum==*(data_buf+num-1)))		return;		
//	if(*(data_buf+3)==0X52)//高度信息
//	{
//		if(*(data_buf+5)==0)//原始高度信息
//		{
//			OF_ALT = (uint16_t)(*(data_buf+6)<<8)|*(data_buf+7) ;
//			alt.alt1=OF_ALT;
//			of_check_f[1]=1;
//		}
//		else if(*(data_buf+5)==1)//融合后高度信息
//		{
//			OF_ALT2 = (uint16_t)(*(data_buf+6)<<8)|*(data_buf+7) ;
//			alt.alt2=OF_ALT2;
//			of_check_f[1]=1;
//		}
//	}
}
/**********************************************************************************************************
*函 数 名: Get_Ano_Laser_height
*功能说明: 匿名激光高度数据获取
*形    参: 无
*返 回 值: 高度值
**********************************************************************************************************/
ALT* Get_Ano_Laser_height(void)
{
	return &alt;
}
/**********************************************************************************************************
*函 数 名: Drv_Laser_Init
*功能说明: 优像激光模块初始化
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
static u8 LASER_LINKOK = 0;	//0:无效，1：有效，2：测试中
static u16 Laser_height_cm;
u8 Drv_Laser_Init(void)
{
	LASER_LINKOK = 2;
	for(u16 i=0; i<1000; i++)
	{
		if(LASER_LINKOK == 1)
			break;
		else
			MyDelayMs(1);
	}
	if(LASER_LINKOK == 2)
		LASER_LINKOK = 0;
	return LASER_LINKOK;
}
/**********************************************************************************************************
*函 数 名: Drv_Laser_GetOneByte
*功能说明: 优像激光模块处理接收数据并进行融合
*形    参: 接收的数据
*返 回 值: 无
**********************************************************************************************************/
void Drv_Laser_ProcessOneByte(u8 data)
{
	static u8 tmp[9];
	static u8 sta = 0;
	static u8 cnt = 0;
	
	if(sta == 0 && data == 0x59)  //判断帧头
	{
		tmp[0] = 0x59;
		sta = 1;
	}
	else if(sta == 1)
	{
		if(data == 0x59)     //判断帧头
		{
			tmp[1] = 0x59;
			sta = 2;
			cnt = 2;
		}
		else
			sta = 0;
	}
	else if(sta == 2)
	{
		tmp[cnt++] = data;
		if(cnt >= 9)
		{
			u8 sum = 0;
			for(u8 i=0; i<8; i++)
				sum += tmp[i];
			if(sum == tmp[8])	       //和校验通过，激光标志位置1
			{
				if(LASER_LINKOK == 2)
					LASER_LINKOK = 1;
				Laser_height_cm = (tmp[2] + ((u16)tmp[3]<<8));   //读取激光高度数据
			}
			sta = 0;
			cnt = 0;
		}
	}
}
/**********************************************************************************************************
*函 数 名: Get_Laser_height
*功能说明: 优像激光模块高度数据获取
*形    参: 无
*返 回 值: 高度值
**********************************************************************************************************/
u16 Get_Laser_height(void)
{
	return Laser_height_cm;
}

u8 Get_LASER_LINKOK(void)
{
	return LASER_LINKOK;
}


