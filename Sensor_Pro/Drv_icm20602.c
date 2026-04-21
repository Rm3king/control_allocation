/******************************************************************************
* 文件名：	Bsp_icm20602.c
* 功  能：	icm20602驱动
* 备  注：	无
*******************************************************************************/

#include "Drv_icm20602.h"
#include "DUT_Data.h"
#include "Bsp_GPIO.h"

static s16 ICM_Acc_Original[VEC_XYZ];
static s16 ICM_Gyro_Original[VEC_XYZ];
static s16 ICM_Tempreature;//icm20602中读取的原始温度值
float ICM_Tempreature_C;//icm20602中读取的温度值转换摄氏度的结果，计算公式：sensor.Tempreature_C = sensor.Tempreature/326.8f + 25 
/******************************************************************************
* 函  数：void icm20602_enable(u8 ena)
* 功  能：使能外设icm20602
* 参  数：	ena：为1时使能，为0时禁用
* 返回值：无
* 备  注：无
* 示  例：icm20602_enable(1);
*******************************************************************************/
void icm20602_enable(u8 ena)
{
	if(ena)
		ROM_GPIOPinWrite(ICM20602_CS_PORT, ICM20602_CS_PIN,0);
	else
		ROM_GPIOPinWrite(ICM20602_CS_PORT, ICM20602_CS_PIN,ICM20602_CS_PIN);
}
/******************************************************************************
* 函  数：void icm20602_readbuf(u8 reg, u8 length, u8 *data)
* 功  能：从icm20602批量读取数据
* 参  数：	reg：读取数据的起始地址
*			length：读取数据的长度
*			data：数据存储的指针
* 返回值：无
* 备  注：无
* 示  例：	u8 mpu_buffer[14];
*			icm20602_readbuf(MPUREG_ACCEL_XOUT_H,14,mpu_buffer);
*******************************************************************************/
void icm20602_readbuf(u8 reg, u8 length, u8 *data)
{
	/*使能icm20602*/
	icm20602_enable(1);
	/*读取数据*/
	Drv_Spi0SingleWirteAndRead(reg|0x80);
	Drv_Spi0Receive(data,length);
	/*禁用icm20602*/
	icm20602_enable(0);
}
/******************************************************************************
* 函  数：u8 icm20602_writebyte(u8 reg, u8 data)
* 功  能：写入icm20602数据
* 参  数：	reg：要写入的地址
*			data：要写入的数据
* 返回值：无
* 备  注：用于初始化配置icm20602
* 示  例：icm20602_writebyte(MPU_RA_PWR_MGMT_1,0x80);
*******************************************************************************/
u8 icm20602_writebyte(u8 reg, u8 data)
{
	u8 status;
	
	icm20602_enable(1);
	status = Drv_Spi0SingleWirteAndRead(reg);
	Drv_Spi0SingleWirteAndRead(data);
	icm20602_enable(0);
	return status;
}
/******************************************************************************
* 函  数：void icm20602_writeBit(u8 reg, u8 bitNum, u8 data) 
* 功  能：写icm20602指定位
* 参  数：	reg：要写入的地址
*			bitNum：要写入的位，范围0-7
*			data：要写入的数据
* 返回值：无
* 备  注：用于初始化配置icm20602
* 示  例：icm20602_writeBit ( MPUREG_INT_ENABLE, ICM_INTERRUPT_DATA_RDY_BIT, 1 );
*******************************************************************************/
void icm20602_writeBit(u8 reg, u8 bitNum, u8 data) 
{
    u8 b;
	/*读取该地址的数据*/
    icm20602_readbuf(reg, 1, &b);
	/*进行位运算*/
	if(data)
	{
		b |= (1<<bitNum);
	}
	else
	{
		b &= ~(1<<bitNum);
	}
    //b = (data != 0) ? (b | (1 << bitNum)) : (b & ~(1 << bitNum));
	/*写入icm20602*/
	icm20602_writebyte(reg, b);
}

static u8 ICM_ID;
/******************************************************************************
* 函  数：u8 Bsp_icm20602Init(void)
* 功  能：icm20602初始化
* 参  数：无
* 返回值：	1：初始化成功，0：初始化失败
* 备  注：配置为1ms中断模式，接到MCU上，触发外部中断
*******************************************************************************/
u8 Drv_icm20602Init(void)
{
	icm20602_writebyte(MPU_RA_PWR_MGMT_1,0x80);
	MyDelayMs(10);
	icm20602_writebyte(MPU_RA_PWR_MGMT_1,0x01);
	MyDelayMs(10);
	
	u8 tmp;
	icm20602_readbuf(MPUREG_WHOAMI, 1, &tmp);
	if(tmp != MPU_WHOAMI_20602)
	return 0;

	/*复位reg*/
	icm20602_writebyte(MPU_RA_SIGNAL_PATH_RESET,0x03);
	MyDelayMs(10);
	/*复位reg*/
	icm20602_writebyte(MPU_RA_USER_CTRL,0x01);	
	MyDelayMs(10);

	icm20602_writebyte(0x70,0x40);//dmp 
	MyDelayMs(10);
	icm20602_writebyte(MPU_RA_PWR_MGMT_2,0x00);
	MyDelayMs(10);
	//不分频，配置内部lpf以后，最高1000hz采样，同时对应产生1ms中断
	icm20602_writebyte(MPU_RA_SMPLRT_DIV,0);
	MyDelayMs(10);
	
	/*陀螺仪LPF 20HZ*/
	icm20602_writebyte(MPU_RA_CONFIG,ICM20602_LPF_20HZ);
	MyDelayMs(10);
	/*陀螺仪量程 +-2000dps*/
	icm20602_writebyte(MPU_RA_GYRO_CONFIG,(3 << 3));
	MyDelayMs(10);
	/*加速度计量程 +-16G*/
	icm20602_writebyte(MPU_RA_ACCEL_CONFIG,(3 << 3));
	MyDelayMs(10);
	/*加速度计LPF 20HZ*/
	icm20602_writebyte(0X1D,0x04);
	MyDelayMs(10);
	/*关闭低功耗*/
	icm20602_writebyte(0X1E,0x00);
	MyDelayMs(10);
	/*关闭FIFO*/
	icm20602_writebyte(0X23,0x00);
	MyDelayMs(10);
	/*配置icm20602的中断功能*/
	icm20602_writeBit ( MPUREG_INT_PIN_CFG, ICM_INTCFG_INT_LEVEL_BIT, ICM_INTMODE_ACTIVEHIGH );
	icm20602_writeBit ( MPUREG_INT_PIN_CFG, ICM_INTCFG_INT_OPEN_BIT, ICM_INTDRV_PUSHPULL );
	icm20602_writeBit ( MPUREG_INT_PIN_CFG, ICM_INTCFG_LATCH_INT_EN_BIT, ICM_INTLATCH_50USPULSE);
	icm20602_writeBit ( MPUREG_INT_PIN_CFG, ICM_INTCFG_INT_RD_CLEAR_BIT, ICM_INTCLEAR_ANYREAD );
	icm20602_writeBit ( MPUREG_INT_ENABLE, ICM_INTERRUPT_DATA_RDY_BIT, 1 );
	Drv_Icm20602ReadyPinInit();
	//读取ID
	icm20602_readbuf(MPU_RA_WHO_AM_I, 1, &ICM_ID);
	if(ICM_ID == 0X12)
	{
		return 1;
	}
	else
	{
		return 0;
	}
}

/******************************************************************************
* 函  数：void Drv_icm20602_Original_Read(void)
* 功  能：读取icm20602的数据
* 参  数：icm_data：用于存储icm20602数据的结构体指针
* 返回值：无
* 备  注：无
*******************************************************************************/
void Drv_icm20602_Original_Read(void)
{
	u8 mpu_buffer[14];
	/*读取传感器寄存器，连续读取14个字节*/
	icm20602_readbuf(MPUREG_ACCEL_XOUT_H,14,mpu_buffer);	
	/*存储原始加速度数据*/
	ICM_Acc_Original[X] = (s16)((((u16)mpu_buffer[0]) << 8) | mpu_buffer[1]);
	ICM_Acc_Original[Y] = (s16)((((u16)mpu_buffer[2]) << 8) | mpu_buffer[3]);
	ICM_Acc_Original[Z] = (s16)((((u16)mpu_buffer[4]) << 8) | mpu_buffer[5]);
	/*存储原始角速度数据*/
	ICM_Gyro_Original[X] = (s16)((((u16)mpu_buffer[ 8]) << 8) | mpu_buffer[ 9]) ;
	ICM_Gyro_Original[Y] = (s16)((((u16)mpu_buffer[10]) << 8) | mpu_buffer[11]) ;
	ICM_Gyro_Original[Z] = (s16)((((u16)mpu_buffer[12]) << 8) | mpu_buffer[13]) ;
	
	ICM_Tempreature = ((((s16)mpu_buffer[6]) << 8) | mpu_buffer[7]); //tempreature
	/*icm20602温度*/
//	ICM_Tempreature_C = ICM_Tempreature/326.8f + 25 ;//sensor.Tempreature/340.0f + 36.5f;	
	//icm20602中读取的温度值转换摄氏度的结果，
}

/*
获取变量值与设置变量值函数，从而避免全局变量
获取原始ICM20602数值,注意要运行 Bsp_icm20602_Read函数之后才可以获取数据

*/


s16 Get_ICM_Original_Value(u8 type,u8 XYZ)
{
  if(type == ICM_ACC)
		return	ICM_Acc_Original[XYZ];
  if(type == ICM_GYR)
		return	ICM_Gyro_Original[XYZ];	
  if(type == ICM_TEM)
		return	ICM_Tempreature;
  return 0;		
}
float Get_ICM_Tempreature_C()
{
	return ICM_Tempreature/326.8f+25.0;
}
