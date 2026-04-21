//默认引用：
#include "Ano_Sensor_Basic.h"
#include "Ano_Math.h"


//数据接口定义：
//=========mapping===========
//需要引用的文件：
#include "Bsp_Paramter.h"
#include "Ano_LED.h"

//需要调用引用的外部变量：
#define X_POS_OFFSET_CM    (0)//(Ano_Parame.set.center_pos_cm[X]); //X轴中心偏移存储值
#define Y_POS_OFFSET_CM    (0)//(Ano_Parame.set.center_pos_cm[Y]); //Y轴中心偏移存储值
#define Z_POS_OFFSET_CM    (0)//(Ano_Parame.set.center_pos_cm[Z]); //Z轴中心偏移存储值

//需要操作赋值的外部变量：
#define LED_STA_CALI_ACC   (LED_STA.calAcc)
#define LED_STA_CALI_GYR   (LED_STA.calGyr)


//=========mapping===========

//void Sensor_Basic_Init()
//{
//	/*设置重心相对传感器的偏移量*/
//	Center_Pos_Set();//刚开始设置的000
//	
//	sensor.acc_z_auto_CALIBRATE = 1; //开机自动对准Z轴
//	sensor.gyr_CALIBRATE = 2;//开机自动校准陀螺仪
//}

//void Center_Pos_Set()//导入xyz轴的重心偏移
void Sensor_Basic_Init()
{
	/*设置重心相对传感器的偏移量*/
	Center_Pos_Set();//导入重心偏移
	sensor.acc_z_auto_CALIBRATE = 1; //开机自动对准Z轴，置1表示正在校准z方向加速度
	sensor.gyr_CALIBRATE = 2;//开机自动校准陀螺仪
}



_center_pos_st center_pos;
_sensor_st sensor;

s32 sensor_val[6];
s32 sensor_val_rot[6];
s32 sensor_val_ref[6];
//float sensor_val_lpf[2][6];


s32 sum_temp[7]={0,0,0,0,0,0,0};
s32 acc_auto_sum_temp[3];
s16 acc_z_auto[4];

u16 acc_sum_cnt = 0,gyro_sum_cnt = 0,acc_z_auto_cnt;

s16 g_old[VEC_XYZ];
float g_d_sum[VEC_XYZ] = {500,500,500};

//void mpu_auto_az()
//{
//	if(sensor.acc_z_auto_CALIBRATE)
//	{
//		//
//		LED_STA_CALI_ACC = 1;		
//		acc_z_auto_cnt++;		
//		acc_auto_sum_temp[0] += sensor_val_ref[A_X];
//		acc_auto_sum_temp[1] += sensor_val_ref[A_Y];
//		acc_auto_sum_temp[2] += sensor_val_rot[A_Z];		
//		if(acc_z_auto_cnt>=OFFSET_AV_NUM)
//		{
//			//
//			LED_STA_CALI_ACC = 0;
//			
//			sensor.acc_z_auto_CALIBRATE = 0;
//			acc_z_auto_cnt = 0;

//			for(u8 i = 0;i<3;i++)
//			{			
//				acc_z_auto[i] = acc_auto_sum_temp[i]/OFFSET_AV_NUM;
//				
//				acc_auto_sum_temp[i] = 0;
//			}			
//			acc_z_auto[3] = my_sqrt( GRAVITY_ACC_PN16G*GRAVITY_ACC_PN16G - (my_pow(acc_z_auto[0]) + my_pow(acc_z_auto[1])) );			
//			save.acc_offset[Z] = acc_z_auto[2] - acc_z_auto[3];
//		}		
//	}
//}

void mpu_auto_az()//计算加速度计的偏移量
{
	if(sensor.acc_z_auto_CALIBRATE)//置1表示正在校准
	{
		LED_STA_CALI_ACC = 1;//正在校准的led信号
		acc_z_auto_cnt++;//将测量值取50次相加
		acc_auto_sum_temp[0] += sensor_val_ref[A_X];
		acc_auto_sum_temp[1] += sensor_val_ref[A_Y];
		acc_auto_sum_temp[2] += sensor_val_rot[A_Z];
		if(acc_z_auto_cnt>=OFFSET_AV_NUM)//数据量已经达到50
		{
			LED_STA_CALI_ACC = 0;//校准led信号关闭
			sensor.acc_z_auto_CALIBRATE = 0;//校准结束
			acc_z_auto_cnt = 0;
			
			for(u8 i = 0;i<3;i++)
			{			
				acc_z_auto[i] = acc_auto_sum_temp[i]/OFFSET_AV_NUM;//50次取平均值作为3轴加速度的偏移量
				acc_auto_sum_temp[i] = 0;
			}
			acc_z_auto[3] = my_sqrt( GRAVITY_ACC_PN16G*GRAVITY_ACC_PN16G - (my_pow(acc_z_auto[0]) + my_pow(acc_z_auto[1])) );
//这里是用勾股定理和X、Y方向的加速度来解算的Z方向的加速度			
			save.acc_offset[Z] = acc_z_auto[2] - acc_z_auto[3];//z方向的偏移量单独校准
		}
	}
}



void motionless_check(u8 dT_ms)//判断无人机是否静止，如果静止，flag.motionless 置1
{
	u8 t = 0;

	for(u8 i = 0;i<3;i++)
	{
		g_d_sum[i] += 3*ABS(sensor.Gyro_Original[i] - g_old[i]) ;
//这里是计算陀螺仪的变化量，再减掉时间，这里认为陀螺仪的变化速度比时间慢即为静止状态		
		g_d_sum[i] -= dT_ms ;	
		
		g_d_sum[i] = LIMIT(g_d_sum[i],0,200);
		
		if( g_d_sum[i] > 10)
		{
			t++;
		}
		
		g_old[i] = sensor.Gyro_Original[i];
	}

	if(t>=2)
	{
		flag.motionless = 0;	
	}
	else
	{
		flag.motionless = 1;
	}

}

void MPU6050_Data_Offset() //对陀螺仪和加速度计的数据进行校准
{
	static u8 off_cnt;

	
	if(sensor.gyr_CALIBRATE || sensor.acc_CALIBRATE || sensor.acc_z_auto_CALIBRATE)
	{	
//陀螺仪校准标志位/加速度计校准标志位/z方向加速度校准标志位  置1表示正在校准


///////////////////复位校准值///////////////////////////		
		if(flag.motionless == 0 || sensor_val[A_Z]<(GRAVITY_ACC_PN16G/2) || (flag.mems_temperature_ok == 0))
	//无人机不处于静止状态/z方向的加速度不到g/2/温度标志位被置0，停止校准，所有已采集的数据都归零
  //飞行器校准触发的条件是飞行器静止、基本处于水平放置以及恒温控制允许的情况下才进行偏移量的计算，
  //在以上这些状态，之前的数据舍弃，因此校准值全部归零		
		{
				gyro_sum_cnt = 0;
				acc_sum_cnt=0;
				acc_z_auto_cnt = 0;
				
				for(u8 j=0;j<3;j++)
				{
					acc_auto_sum_temp[j] = sum_temp[G_X+j] = sum_temp[A_X+j] = 0;
				}
				sum_temp[TEM] = 0;
		}		

		
///////////////////////////////////////////////////////////
		off_cnt++;			
		if(off_cnt>=10) //每10次运行次函数采集一次陀螺仪数据
		{	
			off_cnt=0;			
			
			if(sensor.gyr_CALIBRATE) //陀螺仪校准标志位，置1表示正在校准
			{
				//
				LED_STA_CALI_GYR = 1;				 //陀螺仪校准led显示
				gyro_sum_cnt++;
				
				for(u8 i = 0;i<3;i++)
				{
					sum_temp[G_X+i] += sensor.Gyro_Original[i];
				}
				if( gyro_sum_cnt >= OFFSET_AV_NUM ) //采集数据量充足
				{
					//
					LED_STA_CALI_GYR = 0;  //led陀螺仪校准位置0
					
					for(u8 i = 0;i<3;i++)
					{
						save.gyro_offset[i] = (float)sum_temp[G_X+i]/OFFSET_AV_NUM;//取50次平均值作为偏移量
						
						sum_temp[G_X + i] = 0;
					}
					gyro_sum_cnt =0;
					if(sensor.gyr_CALIBRATE == 1)
					{
						if(sensor.acc_CALIBRATE == 0)  //加速度计也校准完成
						{
							data_save();  //将偏移量保存
						}
					}
					sensor.gyr_CALIBRATE = 0;//校准完成
//					ANO_DT_SendString("GYR init OK!");

				}
			}
			
			if(sensor.acc_CALIBRATE == 1)  //校准加速度计
			{
				//
				LED_STA_CALI_ACC = 1; //加速度校准led标志
				acc_sum_cnt++;
				
				sum_temp[A_X] += sensor_val_rot[A_X];//这里匿名写的虽然可以用，但不规范，应该是 sensor.Acc_Original[X]
				sum_temp[A_Y] += sensor_val_rot[A_Y];
				sum_temp[A_Z] += sensor_val_rot[A_Z] - GRAVITY_ACC_PN16G;// - 65535/16;   // +-8G  //减掉重力加速度的z方向的偏移
				sum_temp[TEM] += sensor.Tempreature;

				if( acc_sum_cnt >= OFFSET_AV_NUM )  //已采集充足数据
				{
					//
					LED_STA_CALI_ACC = 0;  //led加速度校准标志位置0
					
					for(u8 i=0 ;i<3;i++)
					{
						save.acc_offset[i] = sum_temp[A_X+i]/OFFSET_AV_NUM; //同样50次取平均值
						
						sum_temp[A_X + i] = 0;
					}

					acc_sum_cnt =0;
					sensor.acc_CALIBRATE = 0;
//					ANO_DT_SendString("ACC init OK!");

					data_save();  //保存数据
				}	
			}
		}
	}
}



	

s16 roll_gz_comp;
float wh_matrix[VEC_XYZ][VEC_XYZ] = 
{
	{1,0,0},
	{0,1,0},
	{0,0,1}

};

void Center_Pos_Set()
{
	center_pos.center_pos_cm[X] = X_POS_OFFSET_CM;//+0.0f;
	center_pos.center_pos_cm[Y] = Y_POS_OFFSET_CM;//-0.0f;
	center_pos.center_pos_cm[Z] = Z_POS_OFFSET_CM;//+0.0f;
}

static float gyr_f[5][VEC_XYZ],acc_f[5][VEC_XYZ];

void Sensor_Data_Prepare(u8 dT_ms)
{	
	float hz = 0 ;
	if(dT_ms != 0) hz = 1000/dT_ms;
//	MPU6050_Read();
	
//	sensor_rotate_func(dT);
	
	/*静止检测*/
	motionless_check(dT_ms);
			
	MPU6050_Data_Offset(); //校准函数
//这个函数只是计算传感器的偏移量，飞行时不执行。只在飞行前计算偏移量。

	/*得出校准后的数据*/
	for(u8 i=0;i<3;i++)
	{ 
		
		sensor_val[A_X+i] = sensor.Acc_Original[i] ;

		sensor_val[G_X+i] = sensor.Gyro_Original[i] - save.gyro_offset[i] ;
		//sensor_val[G_X+i] = (sensor_val[G_X+i] >>2) <<2;
	}
	
	/*可将整个传感器坐标进行旋转*/
//	for(u8 j=0;j<3;j++)
//	{
//		float t = 0;
//		
//		for(u8 i=0;i<3;i++)
//		{
//			
//			t += sensor_val[A_X + i] *wh_matrix[j][i]; 
//		}
//		
//		sensor_val_rot[A_X + j] = t;
//	}

//	for(u8 j=0;j<3;j++)
//	{
//		float t = 0;
//		
//		for(u8 i=0;i<3;i++)
//		{
//			
//			t += sensor_val[G_X + i] *wh_matrix[j][i]; 
//		}
//		
//		sensor_val_rot[G_X + j] = t;
//	}	

	/*赋值*/
	for(u8 i = 0;i<6;i++)
	{
		sensor_val_rot[i] = sensor_val[i];
	}

	/*数据坐标转90度，因为是坐标系的关系*/
	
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
	
	sensor_val_ref[G_X] =  sensor_val_rot[G_Y];
	sensor_val_ref[G_Y] = -sensor_val_rot[G_X];
	sensor_val_ref[G_Z] =  sensor_val_rot[G_Z];

	
	sensor_val_ref[A_X] =  (sensor_val_rot[A_Y] - save.acc_offset[Y] ) ;
	sensor_val_ref[A_Y] = -(sensor_val_rot[A_X] - save.acc_offset[X] ) ;
	sensor_val_ref[A_Z] =  (sensor_val_rot[A_Z] - save.acc_offset[Z] ) ;
//加速度部分怎么到这里减去偏移量？
//这个上边减和下边减是一样的  匿名写的乱
	
	/*单独校准z轴模长*/
	mpu_auto_az();
//save.acc_offset[Z] = acc_z_auto[2] - acc_z_auto[3];//z方向的偏移量单独校准
//======================================================================
	
	/*软件低通滤波*/
	for(u8 i=0;i<3;i++)
	{	
		//		//0.24f，1ms ，50hz截止; 0.15f,1ms,28hz; 0.1f,1ms,18hz
		gyr_f[4][X +i] = (sensor_val_ref[G_X + i] );
		acc_f[4][X +i] = (sensor_val_ref[A_X + i] );
		//
		for(u8 j=4;j>0;j--)//对陀螺仪和加速度计的数据进行了4次低通滤波，滤波系数为0.25
		{
			//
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
		center_pos.gyro_rad[i] =  gyr_f[0][X + i] *RANGE_PN2000_TO_RAD;//0.001065f;转化为弧度
		center_pos.gyro_rad_acc[i] = hz *(center_pos.gyro_rad[i] - center_pos.gyro_rad_old[i]);//进行求导，获得角加速度
	}//计算角加速度，消除旋转对加速度计的测量的结果的影响
	
	center_pos.linear_acc[X] = +center_pos.gyro_rad_acc[Z] *center_pos.center_pos_cm[Y] - center_pos.gyro_rad_acc[Y] *center_pos.center_pos_cm[Z];
	center_pos.linear_acc[Y] = -center_pos.gyro_rad_acc[Z] *center_pos.center_pos_cm[X] + center_pos.gyro_rad_acc[X] *center_pos.center_pos_cm[Z];
	center_pos.linear_acc[Z] = +center_pos.gyro_rad_acc[Y] *center_pos.center_pos_cm[X] - center_pos.gyro_rad_acc[X] *center_pos.center_pos_cm[Y];
//此处三行代码未懂	这部分是针对于设置重心和惯性传感器的相对位置之后的处理，就是对加速度的修正。
//因为陀螺仪与机体重心不完全重合，当有偏移时，角加速度*相对重心的距离，得到线加速度	
	
//======================================================================
	/*赋值*/
	for(u8 i=0;i<3;i++)
	{

		
		sensor.Gyro[X+i] = gyr_f[0][i];//sensor_val_ref[G_X + i];
		
		sensor.Acc[X+i] = acc_f[0][i] - center_pos.linear_acc[i]/RANGE_PN16G_TO_CMSS;//sensor_val_ref[A_X+i];//减去偏移造成的线加速度作为补偿
		//因为一直是将陀螺仪安装在中心位置，所以该值未设置过，为0
	}
	
	/*转换单位
  1弧度=(180/π)°，根据定义，一周的弧度数为2πr/r=2π，360°角=2π弧度，1弧度约为57.3°。
	弧度是角的度量单位，1周角为2π弧度，1平角为π弧度，1直角为π/2弧度		
	*/
		for(u8 i =0 ;i<3;i++)
		{
			/*陀螺仪转换到度每秒，量程+-2000度*/
			sensor.Gyro_deg[i] = sensor.Gyro[i] *0.061036f ;//  /65535 * 4000; +-2000度 0.061，4000/65536

			/*陀螺仪转换到弧度度每秒，量程+-2000度*/
			sensor.Gyro_rad[i] = sensor.Gyro_deg[i] *0.01745f;//sensor.Gyro[i] *RANGE_PN2000_TO_RAD ;//  0.001065264436f //微调值 0.0010652f
		//1°= 0.01745 rad 1rad =57.30° 计算过程: 1° = π / 180 ≈ 0.01745
			/*加速度计转换到厘米每平方秒，量程+-8G*/
			sensor.Acc_cmss[i] = (sensor.Acc[i] *RANGE_PN16G_TO_CMSS );//   /65535 * 16*981; +-16G  #define RANGE_PN16G_TO_CMSS  0.4790f
			// 16*981 / 32767
		
		}

}
