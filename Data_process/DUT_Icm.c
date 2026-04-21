#include "DUT_Icm.h"
#include "Drv_icm20602.h"
#include "DUT_Math.h"
//#include "APP_DT.h"
#include "Bsp_Led.h"
#include "DUT_Data.h"
#include "DUT_Sensor_Basic.h"
#include "bsp_oled.h"
//_icm_st icm_data;


u8 flag_ACC_Offset = 0;  //加速度零偏校正标志位置位
u8 flag_GYRO_Offset = 0;  //陀螺仪零偏校正标志位置位
u8 flag_IMU_motionless = 0;  //imu是否处于静止标志位

//static s16 ICM_Acc_Original[VEC_XYZ];
//static s16 ICM_Gyro_Original[VEC_XYZ];

float ICM_Acc_Offset[VEC_XYZ]; //加速度偏移量
float ICM_Gyr_Offset[VEC_XYZ]; //陀螺仪偏移量
float ICM_Acc_Scale[VEC_XYZ];  //加速度偏移系数

static float ICM_Acc_Sub_Offset[VEC_XYZ]; //加速度减去偏移量的值
static float ICM_Gyr_Sub_Offset[VEC_XYZ]; //陀螺仪减去偏移量的值

static float Tem_Acc_Sub_Offset[VEC_XYZ]; //加速度减去偏移量的值，临时量，用于对应匿名上位机机头方向调整
static float Tem_Gyr_Sub_Offset[VEC_XYZ]; //陀螺仪减去偏移量的值，临时量，用于对应匿名上位机机头方向调整

float IMU_Acc_cmss[VEC_XYZ]; //滤波之后，加速度转换的厘米每秒，用于姿态结算
float IMU_Gyr_rad[VEC_XYZ];  //滤波之后，陀螺仪转换的弧度每秒，用于姿态结算
float IMU_Gyr_deg[VEC_XYZ];  //滤波之后，陀螺仪转换的度每秒，用于角速度环的反馈

static Vector3f_t IMU_Gyr_offset;
static Vector3f_t IMU_Gyr_scale;
/******************************************************************************
函数原型：	
功    能：	加速度零偏校正标志位置位
*******************************************************************************/ 
void ACC_Offset_CALI(void)
{
	flag_ACC_Offset=1;
	//SetLED_calAcc(1);	
}

/******************************************************************************
函数原型：	void Do_GYRO_Offset(void)
功    能：	陀螺仪零偏校正标志位置位
*******************************************************************************/ 
void GYRO_Offset_CALI(void)
{
	flag_GYRO_Offset=1;
	//SetLED_calGyr(1);
}



static float g_d_sum[VEC_XYZ] = {200,200,200};
static float g_old[VEC_XYZ];

//设置为500的原因，如果静止情况下，该值会不断减小，达到最后稳定为很小值状态。如果为运动，则一直上涨
void motionless_check(u8 call_nms) //静止检测函数，用于偏移校准
{
	u8 t = 0;
	for(u8 i = 0;i<3;i++)
	{
		g_d_sum[i] += 3*ABS(Get_ICM_Original_Value(ICM_GYR,i) - g_old[i]) ;
//这里是计算陀螺仪的变化量，再减掉时间，这里认为陀螺仪的变化速度比时间慢即为静止状态		
		g_d_sum[i] -= call_nms; //根据调用频率减去该值		
		g_d_sum[i] = LIMIT(g_d_sum[i],0,200); //若为1ms调用周期，则最少200ms减到0
		
		if( g_d_sum[i] > 10)//如果大于10，则让轴的数量标志值累加
		{
			t++;
		}		
		g_old[i] = Get_ICM_Original_Value(ICM_GYR,i);
	}
	if(t>=2) //如果两个轴在动，则表示飞控不处于静止状态
	{
		flag_IMU_motionless = 0;	
	}
	else
	{
		flag_IMU_motionless = 1;
	}	
}

/**********************************************************************************************************
*函 数 名: GyroCalibration
*功能说明: 陀螺仪校准
*形    参: 陀螺仪原始数据
*返 回 值: 无
**********************************************************************************************************/
void GyroCalibration(void)
{
    const int16_t CALIBRATING_GYRO_CYCLES = 1000;
    static float gyro_sum[3] = {0, 0, 0},ICM_GYR_Original_Value[3];
    Vector3f_t gyro_cali_temp;
    static int16_t count = 0;
    static uint8_t staticFlag=0;
		static uint8_t step;
		static bool success;		
		
    if(!flag_GYRO_Offset) return;
    //陀螺仪校准过程中如果检测到飞机不是静止状态则认为校准失败
    if(!flag_IMU_motionless)
    {
       return; //staticFlag = 1;
    }
		/*转化为单位进制 进行校准*/
		ICM_GYR_Original_Value[0]=Get_ICM_Original_Value(ICM_GYR,X)*0.061036f;
		ICM_GYR_Original_Value[1]=Get_ICM_Original_Value(ICM_GYR,Y)*0.061036f;
		ICM_GYR_Original_Value[2]=Get_ICM_Original_Value(ICM_GYR,Z)*0.061036f;		
		
    gyro_sum[0] += ICM_GYR_Original_Value[0];
    gyro_sum[1] += ICM_GYR_Original_Value[1];
    gyro_sum[2] += ICM_GYR_Original_Value[2];		
    count++;
		step = 1;
    if(count == CALIBRATING_GYRO_CYCLES)
    {
        count = 0;
        step = 2;

        gyro_cali_temp.x = gyro_sum[0] / CALIBRATING_GYRO_CYCLES;
        gyro_cali_temp.y = gyro_sum[1] / CALIBRATING_GYRO_CYCLES;
        gyro_cali_temp.z = gyro_sum[2] / CALIBRATING_GYRO_CYCLES;
        gyro_sum[0] = 0;
        gyro_sum[1] = 0;
        gyro_sum[2] = 0;

        //检测校准数据是否有效
			
        if((ABS(ICM_GYR_Original_Value[0] - gyro_cali_temp.x) + ABS(ICM_GYR_Original_Value[0] - gyro_cali_temp.x)
                + ABS(ICM_GYR_Original_Value[0] - gyro_cali_temp.x)) < 0.6f && !staticFlag)
        {
						success = 1;
        }
        else
        {
            success = 0;
        }

        if(success)
        {
					
            save.gyro_offset[0] = ICM_Gyr_Offset[0]= gyro_cali_temp.x;
            save.gyro_offset[1] = ICM_Gyr_Offset[1] = gyro_cali_temp.y;
            save.gyro_offset[2] = ICM_Gyr_Offset[2] = gyro_cali_temp.z;
						//EEPROM_SAVE_GYR_OFFSET();
						data_save();
            //保存陀螺仪校准参数


            //发送校准结果
						ANO_DT_SendString("CAL_DONE");

						
        }
        else
        {
            //发送校准结果
					  ANO_DT_SendString("CAL_FAILED");
						        
        }

        staticFlag = 0;

        //发送校准结果
        //MessageSensorCaliFeedbackEnable(GYRO, gyro.cali.step, gyro.cali.success);

        flag_GYRO_Offset = 0;
				//SetLED_calGyr(0);
        step = 0;
    }
}

void Six_sides_calibration(Vector3f_t samples[6], Vector3f_t* new_offset, float new_scale[3][3],float initBeta[3][3])
{
	float offset[3],samples_temp[3][3],samples_temp_inverse[3][3];
	offset[0] = new_offset->x = (samples[4].x+samples[5].x)/2.0;
	offset[1] = new_offset->y	= (samples[2].y+samples[3].y)/2.0;
	offset[2] = new_offset->z	= (samples[0].z+samples[1].z)/2.0;
	for(int i=0;i<3;++i)
	{

		samples_temp[i][0]=samples[i*2].x - offset[0];
		samples_temp[i][1]=samples[i*2].y - offset[1];
		samples_temp[i][2]=samples[i*2].z - offset[2];
	}
	//求逆矩阵
	inverse_matrix(samples_temp, samples_temp_inverse);
	//矩阵乘法
	matrix_multiplication(initBeta, samples_temp_inverse, new_scale);
}
/**********************************************************************************************************
*函 数 名: AccCalibration
*功能说明: 加速度校准
*形    参: 加速度原始数据
*返 回 值: 无
**********************************************************************************************************/
void AccCalibration(void)
{
    static uint16_t samples_count = 0;
    static uint8_t orientationCaliFlag[6];
    static uint8_t currentOrientation;
		static uint8_t step=0;
    static Vector3f_t new_offset;
    static Vector3f_t new_scale;
    static Vector3f_t samples[6];
    static uint8_t caliFlag = 0;
    static uint32_t caliCnt = 0;
		static bool success;
    if(!flag_ACC_Offset)
				return;

//		ANO_DT_SendStrVal("Dec:", GetImuOrientation());		
    /*********************************检测IMU放置方向************************************/
    if(GetImuOrientation() == ORIENTATION_UP && !orientationCaliFlag[ORIENTATION_UP])
    {
        //判断IMU是否处于静止状态
        if(flag_IMU_motionless)
            caliCnt++;
        else
            caliCnt = 0;

        if(caliCnt > 1000)
        {
            caliFlag = 1;
            orientationCaliFlag[ORIENTATION_UP] = 1;
            samples_count = 0;
            step++;
            currentOrientation = ORIENTATION_UP;
            //发送检测提示
						ANO_DT_SendString("CAL_UP_DETECTED");
        }
    }

    if(GetImuOrientation() == ORIENTATION_DOWN && !orientationCaliFlag[ORIENTATION_DOWN])
    {
        //判断IMU是否处于静止状态
        if(flag_IMU_motionless)
            caliCnt++;
        else
            caliCnt = 0;

        if(caliCnt > 1000)
        {
            caliFlag = 1;
            orientationCaliFlag[ORIENTATION_DOWN] = 1;
            samples_count = 0;
            step++;
            currentOrientation = ORIENTATION_DOWN;
            //发送检测提示
						ANO_DT_SendString("CAL_DOWN_DETECTED");

        }
    }

    if(GetImuOrientation() == ORIENTATION_FRONT && !orientationCaliFlag[ORIENTATION_FRONT])
    {
        //判断IMU是否处于静止状态
        if(flag_IMU_motionless)
            caliCnt++;
        else
            caliCnt = 0;

        if(caliCnt > 1000)
        {
            caliFlag = 1;
            orientationCaliFlag[ORIENTATION_FRONT] = 1;
            samples_count = 0;
            step++;
            currentOrientation = ORIENTATION_FRONT;
            //发送检测提示
            ANO_DT_SendString("CAL_FRONT_DETECTED");
        }
    }

    if(GetImuOrientation() == ORIENTATION_BACK && !orientationCaliFlag[ORIENTATION_BACK])
    {
        //判断IMU是否处于静止状态
        if(flag_IMU_motionless)
            caliCnt++;
        else
            caliCnt = 0;

        if(caliCnt > 1000)
        {
            caliFlag = 1;
            orientationCaliFlag[ORIENTATION_BACK] = 1;
            samples_count = 0;
            step++;
            currentOrientation = ORIENTATION_BACK;
            //发送检测提示
					  ANO_DT_SendString("CAL_BACK_DETECTED");

        }
    }

    if(GetImuOrientation() == ORIENTATION_LEFT && !orientationCaliFlag[ORIENTATION_LEFT])
    {
        //判断IMU是否处于静止状态
        if(flag_IMU_motionless)
            caliCnt++;
        else
            caliCnt = 0;

        if(caliCnt > 1000)
        {
            caliFlag = 1;
            orientationCaliFlag[ORIENTATION_LEFT] = 1;
            samples_count = 0;
            step++;
            currentOrientation = ORIENTATION_LEFT;
            //发送检测提示
            ANO_DT_SendString("CAL_LEFT_DETECTED");
        }
    }

    if(GetImuOrientation() == ORIENTATION_RIGHT && !orientationCaliFlag[ORIENTATION_RIGHT])
    {
        //判断IMU是否处于静止状态
        if(flag_IMU_motionless)
            caliCnt++;
        else
            caliCnt = 0;

        if(caliCnt > 1000)
        {
            caliFlag = 1;
            orientationCaliFlag[ORIENTATION_RIGHT] = 1;
            samples_count = 0;
            step++;
            currentOrientation = ORIENTATION_RIGHT;
            //发送检测提示
            ANO_DT_SendString("CAL_RIGHT_DETECTED");
        }
    }
    /****************************************************************************************/

    //分别采集加速度计六个方向的数据，顺序随意，每个方向取500个样本求平均值
    if(caliFlag)
    {
					/*转化为单位进制 进行校准*/
        if(samples_count < 500)
        {
            samples[currentOrientation].x += Get_ICM_Original_Value(ICM_ACC,X)*RANGE_PN16G_TO_G;
            samples[currentOrientation].y += Get_ICM_Original_Value(ICM_ACC,Y)*RANGE_PN16G_TO_G;
            samples[currentOrientation].z += Get_ICM_Original_Value(ICM_ACC,Z)*RANGE_PN16G_TO_G;
            samples_count++;
        }
        else if(samples_count == 500)
        {
            samples[currentOrientation].x /= 500;
            samples[currentOrientation].y /= 500;
            samples[currentOrientation].z /= 500;
            samples_count++;

            caliFlag = 0;
            caliCnt  = 0;


            //mavlink发送当前校准步骤
            switch(currentOrientation)
            {
            case ORIENTATION_UP:
                ANO_DT_SendString("CAL_UP_DONE");
                break;
            case ORIENTATION_DOWN:
                ANO_DT_SendString("CAL_DOWN_DONE");
                break;
            case ORIENTATION_FRONT:
                ANO_DT_SendString("CAL_FRONT_DONE");
                break;
            case ORIENTATION_BACK:
                ANO_DT_SendString("CAL_BACK_DONE");
                break;
            case ORIENTATION_LEFT:
                ANO_DT_SendString("CAL_LEFT_DONE");
                break;
            case ORIENTATION_RIGHT:
                ANO_DT_SendString("CAL_RIGHT_DONE");
                break;
            default:
                break;
            }
        }
    }

    if(step == 6 && samples_count == 501)
    {
        //计算方程解初值
        float initBeta[6];
        initBeta[0] = 0;initBeta[1] = 0;initBeta[2] = 0;
				initBeta[3] = 1;initBeta[4] = 1;initBeta[5] = 1;



        //六面校准法求解传感器误差方程最优解
        //Six_sides_calibration(samples, &new_offset, new_scale, initBeta);
				LevenbergMarquardt(samples, &new_offset, &new_scale, initBeta, 1);//这里new_scale类型是Vector3f_t 此时new_scale[0][0]=new_scale.x 类推[1][1]=y ,[2][2]=z
        //判断校准参数是否正常
			
				if(fabsf(new_scale.x-1.0f) > 0.1f || fabsf(new_scale.y-1.0f) > 0.1f || fabsf(new_scale.z-1.0f) > 0.1f)
        {
            success = false;
        }		

        else if(ABS(new_offset.x) > (1 * 0.35f) || ABS(new_offset.y) > (1 * 0.35f) || ABS(new_offset.z) > (1 * 0.6f))
        {
            success = false;
        }
        else
        {
            success = true;
        }

        for(u8 i=0; i<6; i++)
        {
            samples[i].x = 0;
            samples[i].y = 0;
            samples[i].z = 0;
        }

        if(success)
        {
					//更新系数
            //IMU_Acc_offset = new_offset;
						save.acc_offset[0] = ICM_Acc_Offset[0] = new_offset.x;
						save.acc_offset[1] = ICM_Acc_Offset[1] = new_offset.y;
						save.acc_offset[2] = ICM_Acc_Offset[2] = new_offset.z;
						save.acc_gain[0] = ICM_Acc_Scale[0] = new_scale.x;
						save.acc_gain[1] = ICM_Acc_Scale[1] = new_scale.y;
						save.acc_gain[2] = ICM_Acc_Scale[2] = new_scale.z;
					ANO_DT_SendStrVal("OFFSET0:",ICM_Acc_Offset[0]);
					ANO_DT_SendStrVal("OFFSET1:",ICM_Acc_Offset[1]);
					ANO_DT_SendStrVal("OFFSET2:",ICM_Acc_Offset[2]);
					ANO_DT_SendStrVal("GAIN0:",ICM_Acc_Scale[0]);
					ANO_DT_SendStrVal("GAIN1:",ICM_Acc_Scale[1]);
					ANO_DT_SendStrVal("GAIN2:",ICM_Acc_Scale[2]);
						data_save();
						//EEPROM_SAVE_ACC_OFFSET();
					
					
            //保存加速度校准参数
 /*         ParamUpdateData(PARAM_ACC_OFFSET_X, &acc.cali.offset.x);
            ParamUpdateData(PARAM_ACC_OFFSET_Y, &acc.cali.offset.y);
            ParamUpdateData(PARAM_ACC_OFFSET_Z, &acc.cali.offset.z);
            ParamUpdateData(PARAM_ACC_SCALE_X, &acc.cali.scale.x);
            ParamUpdateData(PARAM_ACC_SCALE_Y, &acc.cali.scale.y);
            ParamUpdateData(PARAM_ACC_SCALE_Z, &acc.cali.scale.z);*/
            //更新mavlink参数
/*          MavParamSetValue(CAL_ACC0_XOFF, acc.cali.offset.x);
            MavParamSetValue(CAL_ACC0_YOFF, acc.cali.offset.y);
            MavParamSetValue(CAL_ACC0_ZOFF, acc.cali.offset.z);
            MavParamSetValue(CAL_ACC0_XSCALE, acc.cali.scale.x);
            MavParamSetValue(CAL_ACC0_YSCALE, acc.cali.scale.y);
            MavParamSetValue(CAL_ACC0_XSCALE, acc.cali.scale.z);*/

            //mavlink发送校准结果
            ANO_DT_SendString("CAL_DONE");
        }
        else
        {
            //mavlink发送校准结果
            ANO_DT_SendString("CAL_FAILED");					
        }

        //发送校准结果
//        MessageSensorCaliFeedbackEnable(ACC, acc.cali.step, acc.cali.success);
        flag_ACC_Offset = 0;
				//SetLED_calAcc(0);
        step = 0;
        for(uint8_t i=0; i<6; i++)
            orientationCaliFlag[i] = 0;
    }
}
_center_pos_st center_pos;
void IMU_Data_Offset(u8 type)//传感器数据预处理 函数(减去偏移量)
{


	if(type ==ICM_ACC)
    if((flag_IMU_motionless ==1) && (flag_ACC_Offset ==1))
		{
			static	u8 count_acc;
	    static  s32 ICM_Acc_Temp[VEC_XYZ];
			if(count_acc==0)
			{
				ICM_Acc_Offset[X] = 0;
				ICM_Acc_Offset[Y] = 0;
				ICM_Acc_Offset[Z] = 0;
				ICM_Acc_Temp[X] = 0;
				ICM_Acc_Temp[Y] = 0;
				ICM_Acc_Temp[Z] = 0;
				count_acc = 1;
				return;
			}
			else
			{
				count_acc++;
				ICM_Acc_Temp[X] += Get_ICM_Original_Value(ICM_ACC,X);
				ICM_Acc_Temp[Y] += Get_ICM_Original_Value(ICM_ACC,Y);
				ICM_Acc_Temp[Z] += Get_ICM_Original_Value(ICM_ACC,Z) - 2048;
			}
			if(count_acc==(OFFSET_CNT+1))
			{
				count_acc--;
				ICM_Acc_Offset[X] = ICM_Acc_Temp[X] / count_acc;
				ICM_Acc_Offset[Y] = ICM_Acc_Temp[Y] / count_acc;
				ICM_Acc_Offset[Z] = ICM_Acc_Temp[Z] / count_acc;
				count_acc = 0;
				flag_ACC_Offset = 0;
	//			EEPROM_SAVE_ACC_OFFSET();//保存偏移量			
			}			
		
		}
	if(type ==ICM_GYR)
    if((flag_IMU_motionless ==1) && (flag_GYRO_Offset ==1))
		{
			static	u8 count_gyr;
	    static  s32 ICM_Gyr_Temp[VEC_XYZ];
			if(count_gyr==0)
			{
				ICM_Gyr_Offset[X] = 0;
				ICM_Gyr_Offset[Y] = 0;
				ICM_Gyr_Offset[Z] = 0;
				ICM_Gyr_Temp[X] = 0;
				ICM_Gyr_Temp[Y] = 0;
				ICM_Gyr_Temp[Z] = 0;
				count_gyr = 1;
				return;
			}
			else
			{
				count_gyr++;
				ICM_Gyr_Temp[X] += Get_ICM_Original_Value(ICM_GYR,X);
				ICM_Gyr_Temp[Y] += Get_ICM_Original_Value(ICM_GYR,Y);
				ICM_Gyr_Temp[Z] += Get_ICM_Original_Value(ICM_GYR,Z);
			}
			if(count_gyr==(OFFSET_CNT+1))
			{
				count_gyr--;
				ICM_Gyr_Offset[X] = ICM_Gyr_Temp[X] / count_gyr;
				ICM_Gyr_Offset[Y] = ICM_Gyr_Temp[Y] / count_gyr;
				ICM_Gyr_Offset[Z] = ICM_Gyr_Temp[Z] / count_gyr;
				count_gyr = 0;
				flag_GYRO_Offset = 0;
	//			EEPROM_SAVE_ACC_OFFSET();//保存偏移量			
			}			
		}		
	
}

//s16 Get_ICM_Offset_Value(u8 type,u8 XYZ) //获取偏移的数据值
//{
//  if(type == ICM_ACC)
//		return	ICM_Acc_Offset[XYZ];
//  if(type == ICM_GYR)
//		return	ICM_Gyr_Offset[XYZ];	
//}

static float gyr_f[5][VEC_XYZ],acc_f[5][VEC_XYZ];

void IMU_Data_Filter(uint8_t nms_Call)//数据处理与单位转换计算 (减去偏移量)*系数
{
//	u8 i;
	float hz = 0 ;
	if(nms_Call != 0) hz = 1000.0/nms_Call;
	/*得出校准后的数据*/
	/*加速度校准的数据是*RANGE_PN16G_TO_G过的所以这里要改*/
	/*最后再除以 RANGE_PN16G_TO_G是为了更正回原来的数据单位*/
	for(u8 i=0;i<3;i++)
	{
		if(flag_ACC_Offset == 0)
			ICM_Acc_Sub_Offset[i] = (Get_ICM_Original_Value(ICM_ACC,i)*RANGE_PN16G_TO_G - Para.set.acc_offset[i])*Para.set.acc_gain[i] / RANGE_PN16G_TO_G;
		else
			ICM_Acc_Sub_Offset[i] = (Get_ICM_Original_Value(ICM_ACC,i)*RANGE_PN16G_TO_G - 0)* 1/ RANGE_PN16G_TO_G;
		
		ICM_Gyr_Sub_Offset[i] = (Get_ICM_Original_Value(ICM_GYR,i)*0.061036f -  ICM_Gyr_Offset[i])*1/ 0.061036f;
	}	
	
/*参考坐标，定义为ANO坐标*
俯视，机头方向为x正方向
     +x
     |
 +y--|--
     |

而陀螺仪坐标
     +y
     |
   --|-- +x
     |
进行了x=y，y=-X	
现在只是数据校准与参考，因此z还是一样	
*/			
  Tem_Acc_Sub_Offset[X] = ICM_Acc_Sub_Offset[Y];
  Tem_Acc_Sub_Offset[Y] = -ICM_Acc_Sub_Offset[X];
  Tem_Acc_Sub_Offset[Z] = ICM_Acc_Sub_Offset[Z];

  Tem_Gyr_Sub_Offset[X] = ICM_Gyr_Sub_Offset[Y];
  Tem_Gyr_Sub_Offset[Y] = -ICM_Gyr_Sub_Offset[X];
  Tem_Gyr_Sub_Offset[Z] = ICM_Gyr_Sub_Offset[Z];	
	
	//校准z轴模长
	/*软件低通滤波*/
	for(u8 i=0;i<3;i++)
	{	
		//0.24f，1ms ，50hz截止; 0.15f,1ms,28hz; 0.1f,1ms,18hz
		gyr_f[4][X +i] = (Tem_Gyr_Sub_Offset[X + i] );
		acc_f[4][X +i] = (Tem_Acc_Sub_Offset[X + i] );
		//
		for(u8 j=4;j>0;j--)//对陀螺仪和加速度计的数据进行了4次低通滤波，滤波系数为0.25
		{

			gyr_f[j-1][X +i] += GYR_ACC_FILTER *(gyr_f[j][X +i] - gyr_f[j-1][X +i]);
			acc_f[j-1][X +i] += GYR_ACC_FILTER *(acc_f[j][X +i] - acc_f[j-1][X +i]);
		}		
//		LPF_1_(100,dT_ms*1e-3f,sensor_val_ref[G_X + i],sensor.Gyro[X +i]);
//		LPF_1_(100,dT_ms*1e-3f,sensor_val_ref[A_X + i],sensor.Acc[X +i]);				
	}
			/*旋转加速度补偿*/
//======================================================================
	
	for(u8 i=0;i<3;i++)
	{	
		center_pos.gyro_rad_old[i] = center_pos.gyro_rad[i];
		center_pos.gyro_rad[i] =  gyr_f[0][X + i] *RANGE_PN2000_TO_RAD;//0.001065f;
		center_pos.gyro_rad_acc[i] = hz *(center_pos.gyro_rad[i] - center_pos.gyro_rad_old[i]);
	}
	
	center_pos.linear_acc[X] = +center_pos.gyro_rad_acc[Z] *center_pos.center_pos_cm[Y] - center_pos.gyro_rad_acc[Y] *center_pos.center_pos_cm[Z];
	center_pos.linear_acc[Y] = -center_pos.gyro_rad_acc[Z] *center_pos.center_pos_cm[X] + center_pos.gyro_rad_acc[X] *center_pos.center_pos_cm[Z];
	center_pos.linear_acc[Z] = +center_pos.gyro_rad_acc[Y] *center_pos.center_pos_cm[X] - center_pos.gyro_rad_acc[X] *center_pos.center_pos_cm[Y];
	
//======================================================================	
		for(u8 i =0 ;i<3;i++)
		{
			/*陀螺仪转换到度每秒，量程+-2000度*/
			IMU_Gyr_deg[i] = gyr_f[0][i] *0.061036f ;//  /65535 * 4000; +-2000度 0.061，4000/65536

			/*陀螺仪转换到弧度度每秒，量程+-2000度*/
			IMU_Gyr_rad[i] = IMU_Gyr_deg[i] *0.01745f;//sensor.Gyro[i] *RANGE_PN2000_TO_RAD ;//  0.001065264436f //微调值 0.0010652f
		  //1°= 0.01745 rad 1rad =57.30° 计算过程: 1° = π / 180 ≈ 0.01745
			/*加速度计转换到厘米每平方秒，量程+-8G*/
			IMU_Acc_cmss[i] = (acc_f[0][i] -center_pos.linear_acc[i]/RANGE_PN16G_TO_CMSS)*RANGE_PN16G_TO_CMSS;//  G -> cmss         
			// 16*981 / 32767		
		}	
		//ANO_DT_SendStrVal("ACC-Z:",acc_f[0][2]);	
}

float Get_IMU_Dat(u8 type,u8 XYZ) //
{
  if(type == ICM_ACC)
		return	IMU_Acc_cmss[XYZ] / RANGE_PN16G_TO_CMSS;
  if(type == ICM_GYR)
		return	gyr_f[0][XYZ] ;
//  if(type == IMU_Gyr_DEG) 
//    return	IMU_Gyr_deg[XYZ];		
	return 0;
}


//#define IMU_Gyr_DEG 4 //用于返回陀螺仪度每秒的值
float Get_IMU_Prepare_Dat(u8 type,u8 XYZ) //获取减去偏移与滤波完之后的用于姿态结算的加速度与陀螺仪值
{
  if(type == ICM_ACC)
		return	IMU_Acc_cmss[XYZ];
  if(type == ICM_GYR)
		return	IMU_Gyr_rad[XYZ];
  if(type == IMU_Gyr_DEG) 
    return	IMU_Gyr_deg[XYZ];		
	return 0;
}
void Set_ACC_GYR_OFFSET(float ACC_OFFSET,float ACC_GAIN,float GYR_OFFSET,u8 XYZ)
{
	ICM_Acc_Offset[XYZ] = ACC_OFFSET;
	ICM_Gyr_Offset[XYZ] = GYR_OFFSET;
//	ICM_Acc_Offset[XYZ] = 0;
//	ICM_Gyr_Offset[XYZ] = 0;	
	ICM_Acc_Scale[XYZ] = ACC_GAIN;//暂时
}
u8 Get_GYRO_Offset_flag(void)
{
	return flag_GYRO_Offset;
}
u8 Get_ACC_Offset_flag(void)
{
	return flag_ACC_Offset;
}