
#include "Ano_Pid.h"
#include "Ano_Math.h"
#include "Ano_Filter.h"

//typedef struct
//{
//	u8 fb_d_mode;  //始终为0
//	float kp;			 //比例系数
//	float ki;			 //积分系数
//	float kd_ex;		 	 //微分系数
//	float kd_fb; //previous_d 微分先行系数
////	float inc_hz;  //不完全微分低通系数
////	float k_inc_d_norm; //Incomplete 不完全微分 归一（0,1）
//	float k_ff;		 //前馈系数 

//}_PID_arg_st;


//typedef struct
//{
//	float err;//误差，即期望-反馈值
//	float exp_old;//上次计算时的期望值，用于对期望进行微分
//	float feedback_old;//上次计算时的反馈值，用于对反馈进行微分
//	float fb_d;//反馈的微分
//	float fb_d_ex;//因为整个代码没有用过fb_d_mode,所以这个变量也没有用过
//	float exp_d;//期望的微分

////	float err_d_lpf;
//	float err_i;//对误差进行微分的值
//	float ff;//没有使用过
//	float pre_d;//没有使用过
//	float out;//pid计算的输出结果
//}_PID_val_st;


//说明：inte_d_lim为积分误差限幅，即单次的数据限幅，inte_lim为整个积分值的限幅，为抗饱和积分。
//PID参数结构体共有5个参数，决定PID的种类。
//kd_ex=kd_fb=kd时，为基本的pid，
//kd_ex为0时，只对反馈值进行微分，即微分先行，
//k_ff不为0时引入前馈补偿。

float PID_calculate( float dT_s,            //周期（单位：秒）
										float in_ff,				//前馈值
										float expect,				//期望值（设定值）
										float feedback,			//反馈值（）
										_PID_arg_st *pid_arg, //PID参数结构体
										_PID_val_st *pid_val,	//PID数据结构体
										float inte_d_lim,//积分误差限幅 为积分误差限幅，即单次的数据限幅
										float inte_lim			//integration limit，积分限幅									
										 )	
{
	float differential,hz;
	hz = safe_div(1.0f,dT_s,0);
	
//	pid_arg->k_inc_d_norm = LIMIT(pid_arg->k_inc_d_norm,0,1);
	

	
	pid_val->exp_d = (expect - pid_val->exp_old) *hz; //对期望值求微分
	
	if(pid_arg->fb_d_mode == 0)
	{
		pid_val->fb_d = (feedback - pid_val->feedback_old) *hz;  //对反馈值求微分
	}
	else
	{
		pid_val->fb_d = pid_val->fb_d_ex;
	}	
	differential = (pid_arg->kd_ex *pid_val->exp_d - pid_arg->kd_fb *pid_val->fb_d);  //微分项
	
	pid_val->err = (expect - feedback);	 //期望－反馈=误差

	pid_val->err_i += pid_arg->ki *LIMIT((pid_val->err ),-inte_d_lim,inte_d_lim )*dT_s;//)*T;//+ differential/pid_arg->kp //积分增量限幅
	//pid_val->err_i += pid_arg->ki *(pid_val->err )*T;//)*T;//+ pid_arg->k_pre_d *pid_val->feedback_d
	pid_val->err_i = LIMIT(pid_val->err_i,-inte_lim,inte_lim);  //积分限幅
	
	
	
	pid_val->out = pid_arg->k_ff *in_ff   //前馈
	    + pid_arg->kp *pid_val->err    //比例项
			+	differential  //微分项
//	    + pid_arg->k_inc_d_norm *pid_val->err_d_lpf + (1.0f-pid_arg->k_inc_d_norm) *differential
    	+ pid_val->err_i;  //积分项
	
	pid_val->feedback_old = feedback;  //更新微分用的反馈值
	pid_val->exp_old = expect;  //更新微分用的期望值
	
	return (pid_val->out);
}

//说明：inte_d_lim为积分误差限幅，即单次的数据限幅，inte_lim为整个积分值的限幅，为抗饱和积分。



/******************* (C) COPYRIGHT 2016 ANO TECH *****END OF FILE************/


