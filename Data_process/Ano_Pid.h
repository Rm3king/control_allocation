#ifndef __ANO_PID_H
#define __ANO_PID_H
#include "Ano_FcData.h"
/*=====================================================================================================================
						 *****
=====================================================================================================================*/
typedef struct
{
	u8 fb_d_mode;  //始终为0
	float kp;			 //比例系数
	float ki;			 //积分系数
	float kd_ex;		 	 //微分系数
	float kd_fb; //previous_d 微分先行系数
//	float inc_hz;  //不完全微分低通系数
//	float k_inc_d_norm; //Incomplete 不完全微分 归一（0,1）
	float k_ff;		 //前馈系数 

}_PID_arg_st;

//说明：此结构体为pid的参数结构体，kd_ex=kd_fb=kd时，为基本的pid，
//kd_ex为0时，只对反馈值进行微分，即微分先行，k_ff不为0时引入前馈补偿
//说明：inte_d_lim为积分误差限幅，即单次的数据限幅，inte_lim为整个积分值的限幅，为抗饱和积分。
//PID参数结构体共有5个参数，决定PID的种类。
//kd_ex=kd_fb=kd时，为基本的pid，
//kd_ex为0时，只对反馈值进行微分，即微分先行，
//k_ff不为0时引入前馈补偿。

typedef struct
{
	float err;//误差，即期望-反馈值
	float exp_old;//上次计算时的期望值，用于对期望进行微分
	float feedback_old;//上次计算时的反馈值，用于对反馈进行微分
	float fb_d;//反馈的微分
	float fb_d_ex;//因为整个代码没有用过fb_d_mode,所以这个变量也没有用过
	float exp_d;//期望的微分

//	float err_d_lpf;
	float err_i;//对误差进行微分的值
	float ff;//没有使用过
	float pre_d;//没有使用过
	float out;//pid计算的输出结果
}_PID_val_st;

float PID_calculate( float T,            //周期
										float in_ff,				//前馈
										float expect,				//期望值（设定值）
										float feedback,			//反馈值
										_PID_arg_st *pid_arg, //PID参数结构体
										_PID_val_st *pid_val,	//PID数据结构体
										float inte_d_lim,  //积分误差限幅
										float inte_lim			//integration limit，积分限幅
										   );			//输出


										
#endif

//位置式PID的，计算公式是
//PID->Out=(PID->Kp * PID->Error) + (PID->Ki * PID->Error_I) + (PID->Kd * PID->Error_D); 
										
										
//平衡车中代码
//void PID_Balance_Cal(Balance_PID * PID,float Angle,float Gyro)
//{
//	PID->Now  = Angle - 2;	//当前角度减去 bias
//	PID->Out  = PID->Kp * PID->Now
//	          + PID->Kd * Gyro; //误差直接用角速度，求微分项就是求角度的变化趋势，也就是求角度的微分，
////他的物理意义实际就是角速度，因此我们直接用陀螺仪角速度乘以微分项系数来表示微分结果
//}										
										
										
/*====================================================================================================  
PID计算部分  
=====================================================================================================*/  
//unsigned int PIDCalc( struct PID *pp, unsigned int NextPoint )  
//{  
//    unsigned int dError,Error;  
//	  Error = pp->SetPoint - NextPoint;          // 偏差     NextPoint为反馈，SetPoint为期望
//    pp->SumError += Error;                     // 积分     
//    dError = pp->LastError - pp->PrevError;    // 当前微分   
//    pp->PrevError = pp->LastError;     
//    pp->LastError = Error;  
//    return (pp->Proportion * Error             // 比例项     
//    + pp->Integral * pp->SumError              // 积分项  
//    + pp->Derivative * dError);                // 微分项  
//}  
//	

/*
比例调节作用：按比例反应系统的偏差,系统一旦出现了偏差,比例调节立即产生调节作用用以减少偏差。
比例作用大,可以加快调节,减少误差,但是过大的比例,使系统的稳定性下降,甚至造成系统的不稳定。

积分调节作用：使系统消除稳态误差,提高无误差度。因为有误差,积分调节就进行,直至无差,积分调节停止,积分调节输出一常值。
积分作用的强弱取决于积分时间常数Ti,Ti越小,积分作用就越强。反之Ti大则积分作用弱,加入积分调节可使系统稳定性下降,动态响应变慢。

PI和PID的区别在于PID加入了微分缓解，可提前放大偏差值，


因此，P承担大部分任务，I是消除P留下的余差，D只为了稳定而存在，其稳定效果应大于I的失稳（也就是使用积分模式造成不稳定时，微分放大了噪声），有大量噪音时，不能用D

一、PI，PD，PID系统的适用范围，不同的控制策略适用于不同的控制系统，对于PID策略，用户也可仅使用其中一部分功能或所有参数来控制不同的系统，例如可以使用PD调节器来调节大滞后环节。

二、PI、PD、PID优缺点：

1、PI调节器，兼顾快速性，减小或消除静差（I调节器无调节静差）,导致反应缓慢

2、PD调节器，调节偏差快速变化时使调解量在最短的时间内得到强化调节，有调节静差，适用于大滞后环节

3、PID调节器，兼顾PD调节器快速性，结合I调节器的无静差特点，达到比较高的调节质量，根据不同需求选用不同调节器，像电源中因为不能过压所以不会有D，都是PI调节器。

*/




