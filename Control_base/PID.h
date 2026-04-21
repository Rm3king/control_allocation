#ifndef _PID_H_
#define _PID_H_


#include <stdio.h>
#include "DUT_math.h"

struct PID_arg
{
    void (*DefinePIDarg)(struct PID_arg* sthis,float k_ff,float ki,float kd_ex,float kd_fb,float kp);    //指向初始化PID控制系数函数
    float  k_ff;               //前馈系数
    float  ki;                 //积分系数
    float  kd_ex;              //期望微分系数
    float  kd_fb;              //反馈微分系数
    float  kp;                 //比例系数
};

struct PID                            //PID数据结构体
{
    float (*PID_Get)(struct PID* sthis,float dT_s,float in_ff,float expect,float feedback,float err_lim,float inte_lim);    //指向PID输出计算函数
    struct PID_arg PIDcoe;                //PID参数存储

    float in_ff;                   //前馈
    float expect;                  //预测值
    float feedback;                //反馈值
    float err_lim;                 //误差值
    float inte_lim;                //积分误差值
    float out;                     //输出量
    float err;                     //当前误差
    float err_i;                   //累计误差
    float exp_d;                   //期望微分
    float feedback_d;              //反馈微分
    float exp_old;                 //前一次期望
    float feedback_old;            //前一次反馈

};

void PID_calculate(struct PID* sthis,float dT_s);


float PID_Get(struct PID* sthis,float dT_s,float in_ff,float expect,float feedback,float err_lim,float inte_lim);    //获取PID输出值函数

void DefinePIDarg(struct PID_arg* sthis,float k_ff,float ki,float kd_ex,float kd_fb,float kp);
#endif
