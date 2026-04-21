#ifndef _DATA_H_
#define _DATA_H_

#include <stdint.h>

#include "config.h"
#include "Ano_DT.h"


#define TRUE  1
#define FALSE 0 

#define FINAL_P 			 0.35f  //电机输出量比例系数
#define THR_INTE_LIM   THR_INTE_LIM_SET/FINAL_P 
#define THR_INTE_LIM_SET   70  //油门积分百分比 %
#define THR_START      35  //油门起调量百分比 %
#define MAX_THR_SET    85  //最大油门百分比 %
#define MAX_ANGLE     25.0f  //最大俯仰/滚转角
#define MAX_SPEED_ROL 200  //角度每秒
#define MAX_SPEED_PIT 200  //角度每秒
#define MAX_ANGULAR_SPEED 1600  //角速度控制环中最大期望角速度(单位:角度每秒)
#define CTRL_1_INTE_LIM 250 //角速度环积分限幅:输出
#define MAX_SPEED 500 //最大水平速度，厘米每秒 cm/s

#define MAX_Z_SPEED_UP 350 //向上最大速度（厘米每秒 cm/s）
#define MAX_Z_SPEED_DW 250 //向下最大速度（厘米每秒 cm/s）




enum
{
	AUTO_TAKE_OFF_NULL = 0,
	AUTO_TAKE_OFF = 1,
	AUTO_TAKE_OFF_FINISH,
	AUTO_LAND,
};

enum pwminmode_e
{
	PWM = 0,
	PPM,
	SBUS,
};

enum
{
 A_X = 0,
 A_Y ,
 A_Z ,
 G_X ,
 G_Y ,
 G_Z ,
 TEM ,
 MPU_ITEMS ,
};

enum
{
	speed=1,
	height,
};

enum
{
 CH_ROL = 0,
 CH_PIT ,
 CH_THR ,
 CH_YAW ,
 AUX1 ,
 AUX2 ,
 AUX3 ,
 AUX4 ,
 CH_NUM,//8
};


enum
{
	MPU_6050_0 = 0,
	MPU_6050_1,
	
};

enum
{
	X = 0,
	Y = 1,
	Z = 2,
	VEC_XYZ,
};

enum
{
	ROL = 0,
	PIT = 1,
	YAW = 2,
	VEC_RPY,
};


enum _power_alarm
{

	HIGH_POWER = 0,
	HALF_POWER,
	LOW_POWER ,
	LOWEST_POWER, 
	

};

enum
{
	MKP = 0,
	MKI,
	MKD,
	MKPID,
};


enum _flight_mode
{
	ATT_STAB = 0,//Attitude stabilization
	LOC_HOLD,
	RETURN_HOME,
	
};

//thr_mode
enum
{
  THR_MANUAL = 0,
	THR_AUTO,
	
};

typedef struct
{
	u8 save_en;
	u8 save_trig;
	u16 time_delay;
}_parameter_state_st ;

typedef struct
{
	u8 start;             //程序运行
	u8 imu;               //IMU状态
	u8 takeoff;           //是否起飞
	
	u8 autotakeoff;      //自动起飞所处模式
	
	u8 power_state;        //电池状态
	
	u8 of_type;						//光流类型 1-> 匿名 2->优象
	 
	
	u8 of_State;          //优像光流及激光数据是否完整有效
	u8 ofon;              //(优像/匿名)光流/激光是否打开用于位置环（需要满足数据有效且处于定点模式）
	u8 anoof;             //匿名光流及激光数据是否完整有效
	
	u8 flying;            //正在飞行
	
  u8 tofvalid;          //优像激光数据有效
  u8 anotofvalid;       //匿名激光数据有效
	
	u8 lock;              //无人机上锁情况
	u8 locking;						//无人机是否正在上锁
	u8 lock_cmd;        	//无人机上锁指令
	u8 unlock_err;        //无人机解锁错误情况
	
	u8 thr_low;						//油门低
	u8 motor;             //无人机马达情况
	
	u8 althold;           //定高状态
	u8 gps;               //GPS状态
	u8 openmv;            //openmv状态
	u8 uwb;               //uwb状态

	u8 baro;							//气压计状态
	u8 ICM;               //惯性传感器状态 

	
	u8 lochold;           //定点状态
	u8 flightmode;        //飞行模式
	u8 returnhome;        //返航状态
	u8 rclossbackhome;    //遥控器信号丢失，需要返航
	u8 rclosssafe;				//遥控器信号丢失，失控保护	
	u8 chloss;            //遥控器发送失控信号(遥控器有信号但飞行器失控) 
} Sta;

extern Sta status;
#define Get_Startstatus(void) status.start
#define Get_IMU_State(void) status.imu
	/*获取光流类型*/
#define Get_OF_type(void) status.of_type
	/*匿名光流及激光是否数据完整有效*/
#define Get_Ano_OF_State(void) status.anoof
	/*优像光流及激光是否数据完整有效*/
#define Get_OF_State(void) status.of_State
	
	/*(优像/匿名)光流/激光是否打开用于位置环（需要满足数据有效且处于定点模式）*/
#define Get_OF_ON(void) status.ofon

	/*优象激光数据是否有效*/
#define Get_TOF_Valid(void) status.tofvalid
	/*匿名激光数据是否有效*/
#define Get_Ano_TOF_Valid(void) status.anotofvalid	
	
#define Get_Flystatus(void) status.flying
	

#define Get_Lockcmd(void) status.lock_cmd
#define Get_LockStatus(void) status.lock

	/*飞机是否起飞*/
#define Get_Takeoffstatus(void) status.takeoff
	/*获取自动起飞状态*/
#define Get_Autotakeoffstatus(void) status.autotakeoff
	/*获取马达状态*/
#define Get_Motor_State(void) status.motor
	
#define Get_GPS_State(void) status.gps
#define Get_UWB_State(void) status.uwb
#define Get_OPENMV_State(void) status.openmv

	
#define Get_RclossbackhomeStatus(void) status.rclossbackhome
#define Get_RclosssafeStatus(void) status.rclosssafe
#define Get_ChlosssafeStatus(void) status.chloss	

#define Get_Flight_Mode(void) status.flightmode
#define Get_PowerState(void) status.power_state

#define Get_Braostatus(void) status.baro
#define Get_ICMstatus(void) status.ICM
#define Get_Unlock_err(void) status.unlock_err
#define Get_Locking(void) status.locking
#define Get_Rc_thr_low(void) status.thr_low

void Set_OF_type(u8 value);
	/*飞机是否正在飞行*/
void Set_Flystatus(u8 value);
  /*飞机是否起飞*/
void Set_Takeoffstatus(u8 value);
	/*设置自动起飞状态*/
void Set_Autotakeoffstatus(u8 value);
	/*设置自动起飞高度*/
void Set_autoheight(u8 value);

void Set_LockStatus(u8 value);
void Set_Lockcmd(u8 value);

void Set_Alt_holdstatus(u8 value);
void Set_Startstatus(u8 value);
void Set_Flight_Mode(u8 value);
/*匿名激光是否有效*/
void Set_Ano_TOF_Valid(u8 value); 
/*优象激光是否有效*/
void Set_TOF_Valid(u8 value);

/*光流工作状态 0失效 1有效*/
void Set_OF_State(u8 value);

void Set_Ano_OF_State(u8 value);

void Set_OF_ON(u8 value);

void Set_GPS_State(u8 value);
void Set_UWB_State(u8 value);
void Set_OPENMV_State(u8 value);
/*气压计状态*/
void Set_Braostatus(u8 value);
/*惯性传感器状态*/
void Set_ICMstatus(u8 value);
/*IMU状态*/
void Set_IMU_State(u8 value);

/*马达状态*/
void Set_Motor_State(u8 value);

void Set_Locking(u8 value);
void Set_Unlock_err(u8 value);

void Set_RclossbackhomeStatus(u8 value);
void Set_RclosssafeStatus(u8 value);
void Set_ChlosssafeStatus(u8 value);

void Set_PowerState(u8 value);
void Set_Rc_thr_low(u8 value);

__packed struct Parameter_s
{
	u16 frist_init;	//飞控第一次初始化，需要做一些特殊工作，比如清空flash
	
	
	u8		pwmInMode;				//接收机模式，分别为PWM型PPM型
	u8		heatSwitch;				//

	float 	acc_offset[VEC_XYZ];  	//加速度计零偏

	float 	gyro_offset[VEC_XYZ]; 	//陀螺仪零偏
	
	float 	surface_vec[VEC_XYZ]; 	//水平面向量
	float 	center_pos_cm[VEC_XYZ]; //重心相对传感器位置偏移量
	
	float 	mag_offset[VEC_XYZ];  	//磁力计零偏
	float 	mag_gain[VEC_XYZ];    	//磁力计校正比例
	
	float 	pid_att_1level[VEC_RPY][MKPID]; //姿态控制角速度环PID参数
	float 	pid_att_2level[VEC_RPY][MKPID]; //姿态控制角度环PID参数
	float 	pid_alt_1level[MKPID];          //高度控制高度速度环PID参数
	float 	pid_alt_2level[MKPID];           //高度控制高度环PID参数
	float 	pid_loc_1level[MKPID];          //位置控制位置速度环PID参数
	float 	pid_loc_2level[MKPID];           //位置控制位置环PID参数

	float 	pid_gps_loc_1level[MKPID];          //位置控制位置速度环PID参数
	float 	pid_gps_loc_2level[MKPID];           //位置控制位置环PID参数

	float   warn_power_voltage;
	float	return_home_power_voltage;
	float   lowest_power_voltage;
	
	float	auto_take_off_height;
	float auto_take_off_speed;
	float auto_landing_speed;
	float idle_speed_pwm;
	float acc_gain[VEC_XYZ];			//加速度计校准比例	
};
typedef union 
{
	//这里使用联合体，长度是4KByte，联合体内部是一个结构体，该结构体内是需要保存的参数
	struct Parameter_s set;
	u8 byte[2048];/*tm4c只有2k eeprom不能再加*/
}Parameter;

extern Parameter Para;

void PID_Rest();
void Parame_Reset(void);

typedef struct
{
	u8 first_f;			//用来记录是否是第一次保存数据，但从来没有用到过
	float acc_offset[VEC_XYZ];	//校准后保存加速度计的零偏
	float gyro_offset[VEC_XYZ];	//校准后保存陀螺仪的零偏
	float acc_gain[VEC_XYZ];	  //加速度计校准比例
	float surface_vec[VEC_XYZ];	//保存水平面向量，但没有用到过
	float mag_offset[VEC_XYZ];	//校准后保存磁力计的零偏
	float mag_gain[VEC_XYZ];	//校准后保存磁力计的校正比例
} _save_st ;
extern _save_st save;//主要用在陀螺仪、加速度计、磁力计校准的过程中保存数据


typedef struct
{
	float vel_limit_xy;   //xy方向上的最大速度限制，用于限幅。
	float vel_limit_z_p;		//Z方向最大上升速度限制
	float vel_limit_z_n;		//z方向最大下降速度限制
	float yaw_pal_limit;	//最大偏航角速度限制
}_fc_sta_var_st;	
extern _fc_sta_var_st fc_stv;//在程序中多处用到，唯一的作用就是限幅


void data_save(void);
void Para_Data_Init(void);
void All_PID_Init(void);

void Ano_Parame_Write_task(u16 dT_ms);

#endif