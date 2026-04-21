#include "PID.h"

void PID_calculate(struct PID* sthis,float dT_s)
{
    float differential,hz;
		hz = safe_div(1.0f,dT_s,0);              //计算出频率
    sthis->exp_d = (sthis->expect - sthis->exp_old) *hz; //对期望值求微分
    sthis->feedback_d = (sthis->feedback - sthis->feedback_old) *hz;  //对反馈值求微分
    differential = (sthis->PIDcoe.kd_ex * sthis->exp_d - sthis->PIDcoe.kd_fb * sthis->feedback_d);  //微分项
    sthis->err = (sthis->expect - sthis->feedback);	 //期望－反馈=误差
    sthis->err_i += sthis->PIDcoe.ki *LIMIT((sthis->err),-sthis->err_lim,sthis->err_lim )*dT_s;   //将误差进行累加
    sthis->err_i = LIMIT(sthis->err_i,-sthis->inte_lim,sthis->inte_lim);  //积分限幅


    sthis->out = sthis->PIDcoe.k_ff *sthis->in_ff /*前馈*/ + sthis->PIDcoe.kp * sthis->err /*比例*/ + differential  /*微分项*/ + sthis->err_i; /*积分项*/
	
		sthis->feedback_old = sthis->feedback;  //更新微分用的反馈值
		sthis->exp_old = sthis->expect;  //更新微分用的期望值

}

float PID_Get(struct PID* sthis,float dT_s,float in_ff,float expect,float feedback,float err_lim,float inte_lim)    //获取PID输出值函数
{
    sthis->in_ff = in_ff;
    sthis->expect = expect;
    sthis->feedback = feedback;
    sthis->err_lim = err_lim;
    sthis->inte_lim = inte_lim;
    PID_calculate(sthis,dT_s);
    return sthis->out;
}

void DefinePIDarg(struct PID_arg* sthis,float k_ff,float ki,float kd_ex,float kd_fb,float kp)
{
   sthis->k_ff = k_ff;
   sthis->ki = ki;                 
   sthis->kd_ex = kd_ex; 
   sthis->kd_fb = kd_fb;                
   sthis->kp = kp;
}
