#include "Data_Mag.h"
#include "Drv_ak8975.h"
#include "DUT_Math.h"
#include "DUT_Icm.h"
#include "DUT_IMU.h"
#include "DUT_LED.h"
#include "Drv_icm20602.h"
#include "DUT_Filter.h"

enum {
    MaxX,
    MinX,
    MaxY,
    MinY,
    MaxZ,
    MinZ
};
uint8_t flag_MAG_Offset = 0;  //加速度零偏校正标志位置位 
static float mag_r[3],IMU_Mag_scale[3],IMU_Mag_offset[3];

static float IMU_Mag_earthMag;
static float MAG[3];

void Mag_sensor_Get(void)
{
	
	/*读取电子罗盘磁力计数据*/
	Bsp_ak8975_Read(mag_r);
	for(u8 i = 0;i<3;i++)
	{
		IMU_Mag_scale[i] = LIMIT(IMU_Mag_scale[i],0.05f,100);
		MAG[i] = (mag_r[i] - IMU_Mag_offset[i]) *IMU_Mag_scale[i] ;		
	}		
}
void Set_MAG_OFFSET(float MAG_OFFSET,float MAG_SCALE,u8 XYZ)
{
	IMU_Mag_offset[XYZ] = MAG_OFFSET;
	IMU_Mag_scale[XYZ] = MAG_SCALE;

}
/**********************************************************************************************************
*函 数 名: MagCalibration
*功能说明: 磁力计校准
*形    参: 磁力计原始数据
*返 回 值: 无
**********************************************************************************************************/
void MagCalibration(u8 nms_Call)
{
    static Vector3f_t samples[6];
    static uint32_t cnt_m=0,cnt_t=0;
    static float cali_rotate_angle = 0;
    static Vector3f_t new_offset;
    static Vector3f_t new_scale;
    Vector3f_t magRaw;
    static float earthMag = 0;
		static u8 step = 0;
		static bool success;
    //计算时间间隔，用于积分
    float deltaT = nms_Call*1e-3f;

    if(flag_MAG_Offset)
    {
				
				if(cnt_t < 60000)
				{
						cnt_t += nms_Call;
				}
				else
				{
					flag_MAG_Offset = 0;
					cnt_t = 0;
					ANO_DT_SendString("TIME OUT!!! Please retry!");
					return;
				}
        //读取罗盘数据
        mag_r[0] = magRaw.x = mag_r[0] * 0.003;// 分辨率0.3uT/LSB  转换为单位进制
        mag_r[1] = magRaw.y = mag_r[1] * 0.003;
			  mag_r[2] = magRaw.z = mag_r[2] * 0.003;
			
        //校准分两个阶段：1.水平旋转 2.机头朝上或朝下然后水平旋转
        //两个阶段分别对飞机的z轴和x轴陀螺仪数据进行积分，记录旋转过的角度
        if(step == 1)
        {
					if(Get_IMU_Data()->z_vec[Z]>0.985f)
					{
						cali_rotate_angle += Get_IMU_Prepare_Dat(IMU_Gyr_DEG, Z) * deltaT;
						//SetLED_calMag(1);
					}
					else
					{
						cali_rotate_angle = 0;
						//SetLED_calMag(100);
					}
        }
        else if(step == 2)
        {
					if(Get_IMU_Data()->z_vec[Z]<0.17f)
          {
						cali_rotate_angle += Get_IMU_Prepare_Dat(IMU_Gyr_DEG, X) * deltaT;
						//SetLED_calMag(3);
					}
					else
					{
						cali_rotate_angle = 0;
						//SetLED_calMag(2);
					}
					
        }

        if(cnt_m == 0)
        {
            step = 1;
            cali_rotate_angle  = 0;
            cnt_m++;

            //发送当前校准步骤
						ANO_DT_SendStrVal("STEP:  ",step);
            //MessageSensorCaliFeedbackEnable(MAG, step, mag.cali.success);
        }
        else 
				if(cnt_m == 1)
        {
            //初始化磁场强度模值
            earthMag = Pythagorous3(magRaw.x, magRaw.y, magRaw.z);
            //初始化采样点
            samples[MaxX] = samples[MinX] = magRaw;
            samples[MaxY] = samples[MinY] = magRaw;
            samples[MaxZ] = samples[MinZ] = magRaw;
            cnt_m++;
        }
        else //cnt_m == 2
        {
            //实时计算磁场强度模值 并对采样值进行一阶低通滤波
            earthMag = earthMag * 0.998f + Pythagorous3(magRaw.x, magRaw.y, magRaw.z) * 0.002f;

            //找到每个轴的最大最小值，并对采样值进行一阶低通滤波
            if(Pythagorous3(magRaw.x, magRaw.y, magRaw.z) < earthMag * 1.5f)
            {
                //找到每个轴的最大最小值，并对采样值进行一阶低通滤波
                if(magRaw.x > samples[MaxX].x)
                {
                    LowPassFilter1st(&samples[MaxX], magRaw, 0.3);
                }
                if(magRaw.x < samples[MinX].x)
                {
                    LowPassFilter1st(&samples[MinX], magRaw, 0.3);
                }
                if(magRaw.y > samples[MaxY].y)
                {
                    LowPassFilter1st(&samples[MaxY], magRaw, 0.3);
                }
                if(magRaw.y < samples[MinY].y)
                {
                    LowPassFilter1st(&samples[MinY], magRaw, 0.3);
                }
                if(magRaw.z > samples[MaxZ].z)
                {
                    LowPassFilter1st(&samples[MaxZ], magRaw, 0.3);
                }
                if(magRaw.z < samples[MinZ].z)
                {
                    LowPassFilter1st(&samples[MinZ], magRaw, 0.3);
                }
            }
            else
            {
                earthMag = earthMag;
            }

            //mavlink发送当前校准进度
            if(step == 1)
            {
								ANO_DT_SendStrVal("Progress_1:  ",ABS(cali_rotate_angle) / 72);
						}							//MavlinkSendNoticeProgress(abs(cali_rotate_angle) / 72);
            else if(step == 2)
						{
								ANO_DT_SendStrVal("Progress_2:  ",(ABS(cali_rotate_angle) + 360) / 72);						
						}							//MavlinkSendNoticeProgress((abs(cali_rotate_angle) + 360) / 72);

            //水平旋转一圈
						
            if(step == 1 && ABS(cali_rotate_angle) > 360)
            {
                step = 2;
                cali_rotate_angle  = 0;
								//SetLED_calMag(2);
                //bsklink发送当前校准步骤
                //MessageSensorCaliFeedbackEnable(MAG, mag.cali.step, mag.cali.success);
                //msklink发送当前校准步骤
								ANO_DT_SendString("Step 1 DONE!");									
                //MavlinkSendNoticeEnable(CAL_DOWN_DONE);
            }
						
            //竖直旋转一圈
            if(step == 2 && ABS(cali_rotate_angle ) > 360)
            {
                cnt_m = 0;
                flag_MAG_Offset = 0;
                step = 3;
                cali_rotate_angle  = 0;
                earthMag = 0;

                //计算当地地磁场强度模值均值
                for(u8 i=0; i<3; i++)
                {
                    earthMag += Pythagorous3((samples[i*2].x - samples[i*2+1].x) * 0.5f,
                                             (samples[i*2].y - samples[i*2+1].y) * 0.5f,
                                             (samples[i*2].z - samples[i*2+1].z) * 0.5f);
                }
								
                earthMag /= 3;

                //计算方程解初值
                float initBeta[6];
                initBeta[0] = (samples[MaxX].x + samples[MinX].x) * 0.5f;
                initBeta[1] = (samples[MaxY].y + samples[MinY].y) * 0.5f;
                initBeta[2] = (samples[MaxZ].z + samples[MinZ].z) * 0.5f;
                initBeta[3] = 1 / earthMag;
                initBeta[4] = 1 / earthMag;
                initBeta[5] = 1 / earthMag;

                //LM法求解传感器误差方程最优解
                LevenbergMarquardt(samples, &new_offset, &new_scale, initBeta, earthMag);

                //判断校准参数是否正常
                if(isnan(new_scale.x) || isnan(new_scale.y) || isnan(new_scale.z))
                {
                    success = false;
                }
                else if(ABS(new_scale.x-1.0f) > 0.8f || ABS(new_scale.y-1.0f) > 0.8f || ABS(new_scale.z-1.0f) > 0.8f)
                {
                    success = false;
                }
                else if(ABS(new_offset.x) > (earthMag * 2) || ABS(new_offset.y) > (earthMag * 2) || ABS(new_offset.z) > (earthMag * 2))
                {
                    success = false;
                }
                else
                {
                    success = true;
                }

                if(success)
                {
                    save.mag_offset[0] = IMU_Mag_offset[0] = new_offset.x;
                    save.mag_offset[1] = IMU_Mag_offset[1] = new_offset.y;
                    save.mag_offset[2] = IMU_Mag_offset[2] = new_offset.z;		
                    save.mag_gain[0] = IMU_Mag_scale[0] = new_scale.x;
                    save.mag_gain[0] = IMU_Mag_scale[1] = new_scale.y;
                    save.mag_gain[0] = IMU_Mag_scale[2] = new_scale.z;										
 
                    IMU_Mag_earthMag = earthMag;
										data_save();
                    //保存校准参数
 /*                   ParamUpdateData(PARAM_MAG_OFFSET_X, &mag.cali.offset.x);
                    ParamUpdateData(PARAM_MAG_OFFSET_Y, &mag.cali.offset.y);
                    ParamUpdateData(PARAM_MAG_OFFSET_Z, &mag.cali.offset.z);
                    ParamUpdateData(PARAM_MAG_SCALE_X, &mag.cali.scale.x);
                    ParamUpdateData(PARAM_MAG_SCALE_Y, &mag.cali.scale.y);
                    ParamUpdateData(PARAM_MAG_SCALE_Z, &mag.cali.scale.z);
                    ParamUpdateData(PARAM_MAG_EARTH_MAG, &mag.earthMag);
                    //更新mavlink参数
                    MavParamSetValue(CAL_MAG0_XOFF, mag.cali.offset.x);
                    MavParamSetValue(CAL_MAG0_YOFF, mag.cali.offset.y);
                    MavParamSetValue(CAL_MAG0_ZOFF, mag.cali.offset.z);
                    MavParamSetValue(CAL_MAG0_XSCALE, mag.cali.scale.x);
                    MavParamSetValue(CAL_MAG0_YSCALE, mag.cali.scale.y);
                    MavParamSetValue(CAL_MAG0_XSCALE, mag.cali.scale.z);

                    //mavlink发送校准结果
                    MavlinkSendNoticeEnable(CAL_DONE);*/
										ANO_DT_SendString("Step 2 DONE!");
                }
                else
                {
                    //mavlink发送校准结果
										ANO_DT_SendString("FAILED!");
                    //MavlinkSendNoticeEnable(CAL_FAILED);
                }

                //bsklink发送校准结果
                //MessageSensorCaliFeedbackEnable(MAG, mag.cali.step, mag.cali.success);
								flag_MAG_Offset = 0;
								//SetLED_calMag(0);
                step = 0;
                earthMag = 0;
            }
        }
    }
}
/**********************************************************************************************************
*函 数 名: MAG_Offset_CALI
*功能说明: 磁力计校准使能
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
void MAG_Offset_CALI(void)
{
    flag_MAG_Offset = 1;
		
}
float Get_MAG_Prepare_Dat(u8 XYZ)
{
		//return 0;
		return MAG[XYZ];
}
u8 Get_MAG_Offset_flag(void)
{
	return flag_MAG_Offset;
}