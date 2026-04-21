#include "Data_Mag.h"
#include "DUT_Imu.h"
#include "DUT_Math.h"
#include "DUT_Filter.h"

#include "Drv_icm20602.h"
#include "drv_spl06.h"
#include "drv_ak8975.h"
#include "DUT_Icm.h"
//#include "ANO_RC.h"

//除了第一个1，0，0，0，其他可以都去掉。没写完的默认都是0,一般只写需要有初值的。
//全局变量和静态变量，默认都是0。只写需要有初值的就行了。
_imu_st imu_data =  
          {1,0,0,0,
					{0,0,0},
					{0,0,0},
					{0,0,0},
					{0,0,0},
					{0,0,0},
					{0,0,0},
					 0,0,0};

static float vec_err[VEC_XYZ];
static float vec_err_i[VEC_XYZ];
static float q0q1,q0q2,q1q1,q1q3,q2q2,q2q3,q3q3,q1q2,q0q3;//q0q0,				
static float mag_yaw_err,mag_err_dot_prudoct,mag_val_f[VEC_XYZ];					
float imu_reset_val;		

static u16 reset_cnt;
					 
_imu_state_st imu_state = {1,1,1,1,1,1,1,1};
static float kp_use = 0.2f,ki_use = 0.01f,mkp_use = 0;
float acc_norm_l,acc_norm_l_recip,q_norm_l;		
float acc_norm[VEC_XYZ];
float d_angle[VEC_XYZ];		 
static float mag_2d_w_vec[2][2] = {{1,0},{1,0}};//地理坐标中，水平面磁场方向恒为南北 (1,0)
float att_matrix[3][3]; //必须由姿态解算算出该矩阵
//世界坐标平面XY转平面航向坐标XY
void w2h_2d_trans(float w[VEC_XYZ],float ref_ax[VEC_XYZ],float h[VEC_XYZ])
{
	h[X] =  w[X] *  ref_ax[X]  + w[Y] *ref_ax[Y];
	h[Y] =  w[X] *(-ref_ax[Y]) + w[Y] *ref_ax[X];
	
}
//平面航向坐标XY转世界坐标平面XY
void h2w_2d_trans(float h[VEC_XYZ],float ref_ax[VEC_XYZ],float w[VEC_XYZ])
{
	w[X] = h[X] *ref_ax[X] + h[Y] *(-ref_ax[Y]);
	w[Y] = h[X] *ref_ax[Y] + h[Y] *  ref_ax[X];
	
}
void a2w_3d_trans(float a[VEC_XYZ],float w[VEC_XYZ])
{
		for(u8 i = 0;i<3;i++)
		{
			float temp = 0;
			for(u8 j = 0;j<3;j++)
			{
				
				temp += a[j] *att_matrix[i][j];
			}
			w[i] = temp;
		}
}
static u8 reset_imu_f;
	/*IMU数据参数初始化*/
void IMU_Data_int()
{
				/*如果准备飞行，复位重力复位标记和磁力计复位标记*/
				if(Get_LockStatus()!=1)
				{
					imu_state.G_reset = imu_state.M_reset = 0;
					reset_imu_f = 0;
				}
				else 
				{
//					if(  flag.motionless == 0)
//					{
////						imu_state.G_reset = 1;//自动复位
//						//sensor.gyr_CALIBRATE = 2;
//					}	
					
					if(reset_imu_f==0 )//&& flag.motionless == 1)
					{
						imu_state.G_reset = 1;//自动复位	
						GYRO_Offset_CALI();//校准陀螺仪，不保存
						reset_imu_f = 1;     //已经置位复位标记
					}
								
				}
									
				if(0) 
				{
					imu_state.gkp = 0.0f;
					imu_state.gki = 0.0f;
					
				}
				else
				{
					if(0)
					{
						imu_state.gkp = 0.2f;
					}
					else
					{
						/*设置重力互补融合修正kp系数*/
						imu_state.gkp = 0.2f;//0.4f;
					}
					
					/*设置重力互补融合修正ki系数*/
					imu_state.gki = 0.01f;
					
					/*设置罗盘互补融合修正ki系数*/
					imu_state.mkp = 0.1f;
				}
				
				imu_state.M_fix_en = 0;		//磁力计修正使能(!!!改为0避免飞机左右飘)
}

/**********************************************************************************************************
*函 数 名: IMU_update
*功能说明: 姿态解算数据准备（构建旋转矩阵，计算陀螺仪加速度计的误差）
*形    参: 陀螺仪加速度计滤波后的值
*返 回 值: 无
**********************************************************************************************************/

void IMU_update(float dT,float gyr_X,float gyr_Y,float gyr_Z, float acc_X,float acc_Y,float acc_Z)
{

	IMU_Data_int();
				
	
//(旋转矩阵需要的一些四元数，先算好调用快一点)	
//		q0q0 = imu->w * imu->w;							
		q0q1 = imu_data.w * imu_data.x;
		q0q2 = imu_data.w * imu_data.y;
		q1q1 = imu_data.x * imu_data.x;
		q1q3 = imu_data.x * imu_data.z;
		q2q2 = imu_data.y * imu_data.y;
		q2q3 = imu_data.y * imu_data.z;
		q3q3 = imu_data.z * imu_data.z;
		q1q2 = imu_data.x * imu_data.y;
		q0q3 = imu_data.w * imu_data.z;
    ////(加速度向量模的倒数)
		acc_norm_l_recip = my_sqrt_reciprocal(my_pow(acc_X) + my_pow(acc_Y) + my_pow(acc_Z));
		acc_norm_l = safe_div(1,acc_norm_l_recip,0); //计算模长  	//(加速度向量模)	
	
		// 加速度计的读数，单位化。
	  acc_norm[0] = acc_X *acc_norm_l_recip;
		acc_norm[1] = acc_Y *acc_norm_l_recip;
		acc_norm[2] = acc_Z *acc_norm_l_recip;
		
  /*下面的代码是把四元数转化为旋转矩阵*/		

		
	// 载体坐标下的x方向向量，单位化。
	//(att_matrix是从机体系a到地理系w的转换矩阵)
	// 载体坐标下的（地理）x方向向量，单位化。	(地面系北方x [1 0 0]T转到机体系中，w到a系旋转矩阵第一列，可以看作地理x方向在机体系的三个分量)																			

    att_matrix[0][0] = imu_data.x_vec[X] = 1 - (2*q2q2 + 2*q3q3);
    att_matrix[0][1] = imu_data.x_vec[Y] = 2*q1q2 - 2*q0q3;
    att_matrix[0][2] = imu_data.x_vec[Z] = 2*q1q3 + 2*q0q2;
		
	// 载体坐标下的y方向向量，单位化。
	// 载体坐标下的（地理）y方向向量，单位化。	(地面系西方y [0 1 0]T转到机体系中，w到a系旋转矩阵第二列，可以看作地理y方向在机体系的三个分量)															
		
    att_matrix[1][0] = imu_data.y_vec[X] = 2*q1q2 + 2*q0q3;
    att_matrix[1][1] = imu_data.y_vec[Y] = 1 - (2*q1q1 + 2*q3q3);
    att_matrix[1][2] = imu_data.y_vec[Z] = 2*q2q3 - 2*q0q1;
		
    // 载体坐标下的z方向向量（等效重力向量、重力加速度向量），单位化。
    // 载体坐标下的（地理）z方向向量（等效重力向量、重力加速度向量），单位化。	(地面系天空z [0 0 1]T转到机体系中，w到a系旋转矩阵第三列，可以看作地理z方向在机体系的三个分量)			

    att_matrix[2][0] = imu_data.z_vec[X] = 2*q1q3 - 2*q0q2;
    att_matrix[2][1] = imu_data.z_vec[Y] = 2*q2q3 + 2*q0q1;
    att_matrix[2][2] = imu_data.z_vec[Z] = 1 - (2*q1q1 + 2*q2q2);
		
		
    // 测量值与等效重力向量的叉积（计算向量误差）。
	/*(这里是把加速度计测量的三轴向量，和载体坐标下的（地理）z方向向量imu->z_vec做叉乘，得到和二者垂直的新向量,
	  acc_norm表示的重力方向来自加速度计，imu->z_vec表示的重力方向来自陀螺仪，这里计算向量外积实质上是在算二者夹角，准备进行融合滤波)		*/		
		
		
    vec_err[X] =  (acc_norm[Y] * imu_data.z_vec[Z] - imu_data.z_vec[Y] * acc_norm[Z]);
    vec_err[Y] = -(acc_norm[X] * imu_data.z_vec[Z] - imu_data.z_vec[X] * acc_norm[Z]);
    vec_err[Z] = -(acc_norm[Y] * imu_data.z_vec[X] - imu_data.z_vec[Y] * acc_norm[X]);
		
		/*磁力计融合  1使能，修正不要在这里关闭*/
		Mag_fusion(dT,1);	

    // 计算姿态。姿态更新（一阶龙格库塔法，wxyz初值为1000）

    imu_data.w = imu_data.w            - imu_data.x*d_angle[X] - imu_data.y*d_angle[Y] - imu_data.z*d_angle[Z];
    imu_data.x = imu_data.w*d_angle[X] + imu_data.x            + imu_data.y*d_angle[Z] - imu_data.z*d_angle[Y];
    imu_data.y = imu_data.w*d_angle[Y] - imu_data.x*d_angle[Z] + imu_data.y            + imu_data.z*d_angle[X];
    imu_data.z = imu_data.w*d_angle[Z] + imu_data.x*d_angle[Y] - imu_data.y*d_angle[X] + imu_data.z;
		
		q_norm_l = my_sqrt_reciprocal(imu_data.w*imu_data.w + imu_data.x*imu_data.x + imu_data.y*imu_data.y + imu_data.z*imu_data.z);
    imu_data.w *= q_norm_l;
    imu_data.x *= q_norm_l;
    imu_data.y *= q_norm_l;
    imu_data.z *= q_norm_l;		
		


/////////////////////////////////////////////解算z轴速度
	//水平面方向向量 (a到w系第一列XY，机体系x [1 0 0]T 转到地面系后的XY向量，也就是航向坐标系的机头指向)
	float hx_vec_reci = my_sqrt_reciprocal(my_pow(att_matrix[0][0]) + my_pow(att_matrix[1][0]));
	imu_data.hx_vec[X] = att_matrix[0][0] *hx_vec_reci;
	imu_data.hx_vec[Y] = att_matrix[1][0] *hx_vec_reci;
	
	
	// 计算载体坐标下的运动加速度。(加速度传感器测量值去掉重力加速度成分，得到机体系中的a_acc与姿态解算无关)

			imu_data.a_acc[0] = (s32)(acc_X - 981 *imu_data.z_vec[0]);
			imu_data.a_acc[1] = (s32)(acc_Y - 981 *imu_data.z_vec[1]);
			imu_data.a_acc[2] = (s32)(acc_Z - 981 *imu_data.z_vec[2]);		
    
		//计算世界坐标下的运动加速度。坐标系为北西天(利用旋转矩阵变换a_acc,得到地理系中的加速度值w_acc)
		for(u8 i = 0;i<3;i++)
		{
			s32 temp = 0;
			for(u8 j = 0;j<3;j++)
			{
				
				temp += imu_data.a_acc[j] *att_matrix[i][j];
			}
			imu_data.w_acc[i] = temp;
		}
		//(再从地理系转换到航向系，得到航向系中加速度值h_acc)
		w2h_2d_trans(imu_data.w_acc,imu_data.hx_vec,imu_data.h_acc);
				
}

/**********************************************************************************************************
*函 数 名: Mag_fusion
*功能说明: 磁力计误差计算并进行互补滤波融合
*形    参: 调用时间周期，磁力计使能开关
*返 回 值: 无
**********************************************************************************************************/
void Mag_fusion(float dT,u8 flag)
{
		static float mag_val[3],gyr[3];
		//电子罗盘赋值为float矢量
			gyr[0]=Get_IMU_Prepare_Dat(ICM_GYR,X);
			gyr[1]=Get_IMU_Prepare_Dat(ICM_GYR,Y);
			gyr[2]=Get_IMU_Prepare_Dat(ICM_GYR,Z);	
	if(flag)
	{
		for(u8 i = 0;i<3;i++)
		{
			mag_val_f[i] = mag_val[i] =(float)Get_MAG_Prepare_Dat(i);

		}	
			
		if(!(mag_val[X] ==0 && mag_val[Y] == 0 && mag_val[Z] == 0))
		{
			//把载体坐标下的罗盘数据转换到地理坐标下
			a2w_3d_trans(mag_val_f,imu_data.w_mag);
			//计算方向向量归一化系数（模的倒数）
			float l_re_tmp = my_sqrt_reciprocal(my_pow(imu_data.w_mag[0]) + my_pow(imu_data.w_mag[1]));
			//计算南北朝向向量
			mag_2d_w_vec[1][0] = imu_data.w_mag[0] *l_re_tmp;
			mag_2d_w_vec[1][1] = imu_data.w_mag[1] *l_re_tmp;
			//计算南北朝向误差(叉乘)，地理坐标中，水平面磁场方向向量应恒为南北 (1,0)
			mag_yaw_err = vec_2_cross_product(mag_2d_w_vec[1],mag_2d_w_vec[0]);
			//计算南北朝向向量点乘，判断同向或反向
			mag_err_dot_prudoct = vec_2_dot_product(mag_2d_w_vec[1],mag_2d_w_vec[0]);
			//若反向，直接给最大误差
			if(mag_err_dot_prudoct<0)
			{
				mag_yaw_err = my_sign(mag_yaw_err) *1.0f;
			}			
			
		}	
	}
	
		for(u8 i = 0;i<3;i++)
		{		
			//(用了这个，这里是利用加速度模长判断，如果水平方向加速度太大，就不能直接把加速度数据看作重力加速度数据，这一轮计算的偏差清零不补偿了)	
			if(acc_norm_l>1060 || acc_norm_l<900)
			{
				vec_err[X] = vec_err[Y] = vec_err[Z] = 0;
			}
			//误差积分（用于互补滤波的pi控制器）
			vec_err_i[i] +=  LIMIT(vec_err[i],-0.1f,0.1f) *dT *ki_use;
							
			//（用的这个，在普通互补融合滤波基础上增加了磁力计补偿）
			if(flag)//补偿
				d_angle[i] = (gyr[i] + (vec_err[i]  + vec_err_i[i]) * kp_use + mag_yaw_err *imu_data.z_vec[i] *mkp_use) * dT / 2 ;
			else
				d_angle[i] = (gyr[i] + (vec_err[i]  + vec_err_i[i]) * kp_use ) * dT / 2 ;
		
		}
    
		

		

  
  /////////////////////修正开关///////////////////////////

		if(imu_state.M_fix_en == 0)//磁力修正使能使能标记
		{
			mkp_use = 0;//不修正
			imu_state.M_reset = 0;//罗盘修正不复位，清除复位标记
		}
		else//M_fix_en == 1
		{
			if(imu_state.M_reset)//
			{
				//通过增量进行对准
				mkp_use = 10.0f;
				if(mag_yaw_err != 0 && ABS(mag_yaw_err)<0.02f)
				{
					imu_state.M_reset = 0;//误差小于2的时候，清除复位标记
				}
			}
			else
			{
				mkp_use = imu_state.mkp; //正常修正
			}
		}

		
		if(imu_state.G_fix_en==0)//重力方向修正使能标记
		{
			kp_use = 0;//不修正
		}
		else//G_fix_en始终为1 
		{
			if(imu_state.G_reset == 0)//正常修正
			{			
				kp_use = imu_state.gkp;
				ki_use = imu_state.gki;
			}
			else//快速修正，通过增量进行对准
			{
				kp_use = 10.0f;
				ki_use = 0.0f;
//				imu->est_speed_w[X] = imu->est_speed_w[Y] = 0;
//				imu->est_acc_w[X] = imu->est_acc_w[Y] = 0;
//				imu->est_acc_h[X] = imu->est_acc_h[Y] =0;
				
				//计算静态误差是否缩小
//				imu_reset_val += (ABS(vec_err[X]) + ABS(vec_err[Y])) *1000 *dT;
//				imu_reset_val -= 0.01f;
				imu_reset_val = (ABS(vec_err[X]) + ABS(vec_err[Y]));
				
				imu_reset_val = LIMIT(imu_reset_val,0,1.0f);
				
				if((imu_reset_val < 0.05f) && (imu_state.M_reset == 0))
				{
					//计时
					reset_cnt += 2;
					if(reset_cnt>400)
					{
						reset_cnt = 0;
						imu_state.G_reset = 0;//已经对准，清除复位标记
					}
				}
				else
				{
					reset_cnt = 0;
				}
			}
		}	
		
}

/**********************************************************************************************************
*函 数 名: calculate_RPY
*功能说明: 计算无人机的俯仰/横滚/偏航角
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
static float t_temp;
void calculate_RPY(void)  //将变换矩阵转化为欧拉角，单位为度
{
	///////////////////////输出姿态角///////////////////////////////
	
		t_temp = LIMIT(1 - my_pow(imu_data.z_vec[X]),0,1);
		
	
		if(ABS(imu_data.z_vec[Z])>0.05f)//避免奇点的运算
		{
			imu_data.pit =  fast_atan2(imu_data.z_vec[X],my_sqrt(t_temp))*57.30f;
			imu_data.rol =  fast_atan2(imu_data.z_vec[Y], imu_data.z_vec[Z])*57.30f; 
			imu_data.yaw = -fast_atan2(imu_data.y_vec[X], imu_data.x_vec[X])*57.30f; 
		}
}

_imu_st *Get_IMU_Data(void)
{
	return &imu_data;
}

_imu_state_st *Get_IMU_Para(void)
{
	return &imu_state;
}



