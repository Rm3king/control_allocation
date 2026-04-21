#ifndef _PARAMETER_H
#define	_PARAMETER_H

#include "config.h"
#include "Ano_FcData.h"

__packed struct Parameter_s  //字节对齐
{
	u16 frist_init;	//飞控第一次初始化，需要做一些特殊工作，比如清空flash
	
	
	u8		pwmInMode;				//接收机模式，分别为PWM型PPM型
	u8		heatSwitch;				//恒温开关，为1时开启恒温控制

	float 	acc_offset[VEC_XYZ];  	//加速度计零偏
	float 	gyro_offset[VEC_XYZ]; 	//陀螺仪零偏
	
	float 	surface_vec[VEC_XYZ]; 	//水平面向量
	float 	center_pos_cm[VEC_XYZ]; //重心相对传感器位置偏移量
	
	float 	mag_offset[VEC_XYZ];  	//磁力计零偏
	float 	mag_gain[VEC_XYZ];    	//磁力计校正比例
	
	float 	pid_att_1level[VEC_RPY][PID]; //姿态控制角速度环PID参数
	float 	pid_att_2level[VEC_RPY][PID]; //姿态控制角度环PID参数
	float 	pid_alt_1level[PID];          //高度控制高度速度环PID参数
	float 	pid_alt_2level[PID];           //高度控制高度环PID参数
	float 	pid_loc_1level[PID];          //位置控制位置速度环PID参数
	float 	pid_loc_2level[PID];           //位置控制位置环PID参数

	float 	pid_gps_loc_1level[PID];          //位置控制位置速度环PID参数
	float 	pid_gps_loc_2level[PID];           //位置控制位置环PID参数

	float   warn_power_voltage;  //警告电压，电压低于此值时警报led亮
	float	  return_home_power_voltage;  //这个值没用到,返航电压
	float   lowest_power_voltage;   //最低解锁电压，低于此值无法解锁
	
	float	auto_take_off_height;   //自动起飞的高度，用于计算自动启飞时的高度速度期望值
	float auto_take_off_speed;    //自动起飞的最大速度，限制自动启飞高度速度期望值
	float auto_landing_speed;     //降落的速度
	float idle_speed_pwm;         //电机的最低转速
};

union Parameter
{
	//这里使用联合体，长度是4KByte，联合体内部是一个结构体，该结构体内是需要保存的参数
/*
Ano_Parame是一个共用体，set和一个2048字节的uint8_t数组byte公用空间，
上电后程序先从EEPROM中读取2048字节数据到共用体Ano_Parame的byte中，从而对共用内存空间的set结构体赋值。
*/	
	struct Parameter_s set;
	u8 byte[2048];
};
extern union Parameter Ano_Parame;  //这里用了一下外部变量

typedef struct
{
	u8 save_en;  //飞控解锁时这个量为0，这个量为1时才能进行存储
	u8 save_trig;  //存储触发变量，要改变变量时将该量置1，save_en为1时这个量会变成2，延时3s后进行存储，同时此变量归零
	u16 time_delay;  //计时3s用的变量
}_parameter_state_st ;
extern _parameter_state_st para_sta;

void Ano_Parame_Read(void);
void Ano_Parame_Write_task(u16 dT_ms);
void PID_Rest(void);
void Parame_Reset(void);

#endif 

