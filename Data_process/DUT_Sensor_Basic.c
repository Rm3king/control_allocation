//默认引用：
#include "DUT_Sensor_Basic.h"//传感器公共变量与相关标志位DUT_FcData.h
#include "DUT_Math.h"
#include "DUT_Icm.h"
#include "Drv_icm20602.h"


//数据接口定义：
//=========mapping===========
//需要引用的文件：
//#include "Bsp_Paramter.h"
#include "DUT_LED.h" //使用LED灯光指示

//需要调用引用的外部变量：
#define X_POS_OFFSET_CM    (0)//(Ano_Parame.set.center_pos_cm[X]); //X轴中心偏移存储值
#define Y_POS_OFFSET_CM    (0)//(Ano_Parame.set.center_pos_cm[Y]); //Y轴中心偏移存储值
#define Z_POS_OFFSET_CM    (0)//(Ano_Parame.set.center_pos_cm[Z]); //Z轴中心偏移存储值

//需要操作赋值的外部变量：
#define LED_STA_CALI_ACC   (LED_STA.calAcc)
#define LED_STA_CALI_GYR   (LED_STA.calGyr)

enum ORIENTATION_STATUS orientationStatus;

/**********************************************************************************************************
*函 数 名: ImuOrientationDetect
*功能说明: 检测传感器放置方向
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
void ImuOrientationDetect(void)
{
    const float CONSTANTS_ONE_G = 1;
    const float accel_err_thr = 0.5;

    Vector3f_t acc;
		acc.x=Get_IMU_Prepare_Dat(ICM_ACC,X)/1000.0;//进制转换
		acc.y=Get_IMU_Prepare_Dat(ICM_ACC,Y)/1000.0;
		acc.z=Get_IMU_Prepare_Dat(ICM_ACC,Z)/1000.0;	
    //读取加速度数据
    
//		ANO_DT_SendStrVal("Z:", Get_IMU_Prepare_Dat(ICM_ACC,Z));
    // [ g, 0, 0 ]
    if (ABS(acc.x - CONSTANTS_ONE_G) < accel_err_thr &&
            ABS(acc.y) < accel_err_thr &&
            ABS(acc.z) < accel_err_thr)
    {
        orientationStatus = ORIENTATION_FRONT;
    }
    // [ -g, 0, 0 ]
    if (ABS(acc.x + CONSTANTS_ONE_G) < accel_err_thr &&
            ABS(acc.y) < accel_err_thr &&
            ABS(acc.z) < accel_err_thr)
    {
        orientationStatus = ORIENTATION_BACK;
    }
    // [ 0, g, 0 ]
    if (ABS(acc.x) < accel_err_thr &&
            ABS(acc.y - CONSTANTS_ONE_G) < accel_err_thr &&
            ABS(acc.z) < accel_err_thr)
    {
        orientationStatus = ORIENTATION_RIGHT;
    }
    // [ 0, -g, 0 ]
    if (ABS(acc.x) < accel_err_thr &&
            ABS(acc.y + CONSTANTS_ONE_G) < accel_err_thr &&
            ABS(acc.z) < accel_err_thr)
    {
        orientationStatus = ORIENTATION_LEFT;
    }
    // [ 0, 0, g ]
    if (ABS(acc.x) < accel_err_thr &&
            ABS(acc.y) < accel_err_thr &&
            ABS(acc.z - CONSTANTS_ONE_G) < accel_err_thr)
    {
        orientationStatus = ORIENTATION_UP;
    }
    // [ 0, 0, -g ]
    if (ABS(acc.x) < accel_err_thr &&
            ABS(acc.y) < accel_err_thr &&
            ABS(acc.z + CONSTANTS_ONE_G) < accel_err_thr)
    {
        orientationStatus = ORIENTATION_DOWN;
    }
}

/**********************************************************************************************************
*函 数 名: GetImuOrientation
*功能说明: 获取传感器放置状态
*形    参: 无
*返 回 值: 状态
**********************************************************************************************************/
enum ORIENTATION_STATUS GetImuOrientation(void)
{
    return orientationStatus;
}
