/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __DUT_FCDATA_H
#define __DUT_FCDATA_H
//飞控相关数据变量与结构体，
/* Includes ------------------------------------------------------------------*/
#include "config.h"



/* Exported types ------------------------------------------------------------*/
#define TRUE  1
#define FALSE 0 

//enum
//{
//	AUTO_TAKE_OFF_NULL = 0,
//	AUTO_TAKE_OFF = 1,
//	AUTO_TAKE_OFF_FINISH,
//	AUTO_LAND,
//};

//enum pwminmode_e
//{
//	PWM = 0,
//	PPM,
//	SBUS,
//};

//enum
//{
// A_X = 0,
// A_Y ,
// A_Z ,
// G_X ,
// G_Y ,
// G_Z ,
// TEM ,
// MPU_ITEMS ,
//};

//	
//enum
//{
// CH_ROL = 0,
// CH_PIT ,
// CH_THR ,
// CH_YAW ,
// AUX1 ,
// AUX2 ,
// AUX3 ,
// AUX4 ,
// CH_NUM,//8
//};

//enum
//{
//	m1=0,
//	m2,
//	m3,
//	m4,
//	m5,
//	m6,
//	m7,
//	m8,

//};

//enum
//{
//	MPU_6050_0 = 0,
//	MPU_6050_1,
//	
//};

//enum
//{
//	X = 0,
//	Y = 1,
//	Z = 2,
//	VEC_XYZ,
//};

//enum
//{
//	ROL = 0,
//	PIT = 1,
//	YAW = 2,
//	VEC_RPY,
//};

//enum
//{
//	KP = 0,
//	KI = 1,
//	KD = 2,
//	PID,
//};

//enum _power_alarm
//{

//	HIGH_POWER = 0,
//	HALF_POWER,
//	LOW_POWER ,
//	LOWEST_POWER, 
//	

//};


//enum _flight_mode
//{
//	ATT_STAB = 0,//Attitude stabilization
//	LOC_HOLD,
//	RETURN_HOME,
//	
//};

////thr_mode
//enum
//{
//  THR_MANUAL = 0,
//	THR_AUTO,
//	
//};

////typedef struct
////{
////	u8 first_f;
////	float acc_offset[VEC_XYZ];
////	float gyro_offset[VEC_XYZ];
////	
////	float surface_vec[VEC_XYZ];
////	
////	float mag_offset[VEC_XYZ];
////	float mag_gain[VEC_XYZ];

////} _save_st ;
////extern _save_st save;

//typedef struct
//{
//	u8 first_f;			//用来记录是否是第一次保存数据，但从来没有用到过
//	float acc_offset[VEC_XYZ];	//校准后保存加速度计的零偏
//	float gyro_offset[VEC_XYZ];	//校准后保存陀螺仪的零偏
//	float surface_vec[VEC_XYZ];	//保存水平面向量，但没有用到过
//	float mag_offset[VEC_XYZ];	//校准后保存磁力计的零偏
//	float mag_gain[VEC_XYZ];	//校准后保存磁力计的校正比例
//} _save_st ;
//extern _save_st save;//主要用在陀螺仪、加速度计、磁力计校准的过程中保存数据

////#define Ture   1
////#define False  0

//typedef struct
//{
//	//基本状态/传感器
//	u8 start_ok;//读取传感器与遥控器的值//判断是否可以开始起飞（初始化完成之后置1），最先决条件
//	u8 sensor_imu_ok;//判断imu是否可用，可用在飞行状态任务中置1
//	u8 mems_temperature_ok;  //恒温控制完成标志，完成置1，如果不适用恒温功能，直接置1，以免影响接下来的操作
//	
//	u8 motion_less;
//	//无人机静止标志，根据陀螺仪原始数据判断，如果变化不大，就认					
//	//	为静止，置1。自我感觉这个主要目的是需要无人机放平稳后再					
//	//	进行校准等操作
//	u8 power_state;//电源电压状态标志，当电压低于允许的最低解锁电压时设为3，否则设为1
//	u8 wifi_ch_en;  //未赋初值，作用不明确。为0时设置遥杆死区，为1时不设置死区？
//	u8 chn_failsafe;  //当接收机输出失控保护信号时置位1
//	u8 rc_loss;	  //丢失遥控信号时置位1
//	u8 rc_loss_back_home;  //在解锁状态下且存在GPS则将其置为1，作用是丢失遥控信号	自动返航
//	u8 gps_ok;	  //未用到

//	
//	//控制状态
//	u8 manual_locked;  //未用到
//	u8 unlock_err;
////解锁发生错误标志，为0时允许解锁。为1时imu异常，不允许解锁。为2时气压计异常，不允许解锁。为3时惯性传感器异常，不允许解锁。为4时电池电压异常，不允许解锁	
//	u8 unlock_cmd;  //无人机解锁命令，为1解锁，为0上锁。
//	u8 unlock_sta;//unlocked  //无人机解锁状态，解锁时置为1
//	u8 thr_low;  //无人机解锁状态，解锁时置为1
//	u8 locking;  //为1或2表示上锁，为0表示未上锁
//	u8 taking_off; //起飞  //为1是表示起飞
//	u8 set_yaw;  //未用到
//	u8 ct_loc_hold;  //未用到
//	u8 ct_alt_hold;  //当高度速度环的反馈与期望相近且高度方向不需要速度时，将其置1，可能是为了调节pid吧，但没有使用

//	
//	//飞行状态
//	u8 flying;  //起飞1秒后置为1，认为已在飞行
//	u8 auto_take_off_land;  //自动起飞时的标志，等于AUTO_LAND自动着陆，等于AUTO_TAKE_OFF_FINISH自动起飞成功，等于AUTO_TAKE_OFF_NULL，不允许自动起飞，等于AUTO_TAKE_OFF允许自动起飞
//	u8 home_location_ok;	 //未使用
//	u8 speed_mode;  //没有赋值，无效使用
//	u8 thr_mode;	 //油门模式，目前只有THR_AUTO一种，但是也没有用到，无效
//	u8 flight_mode;  //AUX1通道模式，为ATT_STAB姿态模式，为LOC_HOLD定点模式，为	RETURN_HOME返航模式
//	u8 flight_mode2;  //AUX2通道模式，值取0,1,2，与flight_mode作用相似
//	u8 gps_mode_en;  //未使用
//	u8 motor_preparation;  //电机准备状态，四个电机都准备就绪置为1
//	u8 locked_rotor;  	//未使用
//	
//	
//}_flag;
//extern _flag flag;  //用的地方特别多，但就是标志位，所有用处已经在上面说过了

////typedef struct
////{
////	float vel_limit_xy;
////	float vel_limit_z_p;
////	float vel_limit_z_n;
////	float yaw_pal_limit;
////}_fc_sta_var_st; //state variable
////extern _fc_sta_var_st fc_stv;

//typedef struct
//{
//	float vel_limit_xy;   //xy方向上的最大速度限制，用于限幅。
//	float vel_limit_z_p;		//Z方向最大上升速度限制
//	float vel_limit_z_n;		//z方向最大下降速度限制
//	float yaw_pal_limit;	//最大偏航角速度限制
//}_fc_sta_var_st;	
//extern _fc_sta_var_st fc_stv;//在程序中多处用到，唯一的作用就是限幅


////typedef struct
////{
////	u8 sonar_on;
////	u8 tof_on;
////	u8 of_flow_on;
////	u8 of_tof_on;
////	u8 baro_on;
////	u8 gps_on;
////	u8 uwb_on;
////	u8 opmv_on;
////	
////}_switch_st;
////extern _switch_st switchs;


//typedef struct
//{
//	u8 sonar_on;		//未使用
//	u8 tof_on;		//是否启用激光（单独模块），程序默认不用
//	u8 of_flow_on;	//在光流高度小于6米，光流质量大于50时打开光流开关（置1）
//	u8 of_tof_on;		//是否起用光流带的激光，6米下起用
//	u8 baro_on;		//气压计开关？进入开关状态任务中直接打开，而且再也不用了
//	u8 gps_on;		//卫星数量大于6且工作于定位或返航模式下打开GPS（置1）
//	u8 uwb_on;		//工作在定位模式下可以开启UWB(感觉还需要其他条件)，置1
//	u8 opmv_on;		//openmv为掉线且工作于定点模式下打开openmv开关，置1
//}_switch_st;
//extern _switch_st switchs;	//开关作用


//typedef struct
//{
//	u8 gyro_ok;  //判断陀螺仪是否初始化成功，成功为1
//	u8 acc_ok;  //判断加速度计是否初始化成功，成功为1
//	u8 mag_ok;  //直接标记罗盘是否OK，可以参与姿态解算置1
//	u8 baro_ok; //判断气压计是否初始化成功，成功为1
//	u8 gps_ok;  //未使用
//	u8 sonar_ok; //未使用
//	u8 tof_ok;   //激光，有效为1
//	u8 of_ok;    //光流，有效为1
//	u8 of_df_ok;  //激光和光流都有，有效为1
//	
//} _sensor_hd_check_st; //Hardware，传感器状态变量
//extern _sensor_hd_check_st sens_hd_check;  //该处定义为公共变量，主要用于判断硬件是否有效
///* Exported constants --------------------------------------------------------*/
///* Exported macro ------------------------------------------------------------*/
///* Exported functions ------------------------------------------------------- */

//void data_save(void);
//void Para_Data_Init(void);


#endif

