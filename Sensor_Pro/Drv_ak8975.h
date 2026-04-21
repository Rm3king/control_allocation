#ifndef _AK8975_H_
#define	_AK8975_H_

#include "main.h"

/**********AK8975的CS使能引脚配置*************/
#define AK_CSPIN_SYSCTL		SYSCTL_PERIPH_GPIOK
#define AK8975_CS_PORT		GPIOK_BASE
#define AK8975_CS_PIN		  GPIO_PIN_2
/**********AK8975的CS使能引脚配置*************/

#define AK8975_WIA_REG          0X00 
#define AK8975_INFO_REG         0X01 
#define AK8975_ST1_REG          0X02 
#define AK8975_HXL_REG          0X03 
#define AK8975_HXH_REG          0X04
#define AK8975_HYL_REG          0X05
#define AK8975_HYH_REG          0X06
#define AK8975_HZL_REG          0X07
#define AK8975_HZH_REG          0X08
#define AK8975_ST2_REG          0X09 
#define AK8975_CNTL_REG         0X0A 
#define AK8975_RSV_REG          0X0B
#define AK8975_ASTC_REG         0X0C 
#define AK8975_TS1_REG          0X0D
#define AK8975_TS2_REG          0X0E
#define AK8975_I2CDIS_REG       0X0F 
#define AK8975_ASAX_REG         0X10 
#define AK8975_ASAY_REG         0X11
#define AK8975_ASAZ_REG         0X12

void Drv_AK8975CSPinInit(void);
void Bsp_ak8975_Read(float* mag_val);

u8 Drv_AK8975Init(void); //读取ID函数

#endif

