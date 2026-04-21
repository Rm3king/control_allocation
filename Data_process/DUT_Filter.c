
#include "DUT_Filter.h"
#include "DUT_Math.h"


/**********************************************************************************************************
*函 数 名: LowPassFilter1st
*功能说明: 一阶低通滤波器
*形    参: 数据指针 新数据 滤波系数(新数据权重）
*返 回 值: 无
**********************************************************************************************************/
void LowPassFilter1st(Vector3f_t* data, Vector3f_t newData, float coff)
{
    data->x = data->x * (1 - coff) + newData.x * coff;
    data->y = data->y * (1 - coff) + newData.y * coff;
    data->z = data->z * (1 - coff) + newData.z * coff;
}


void inte_fix_filter(float dT,_inte_fix_filter_st *data)
{
	float ei_lim_val;
	
	if(data->ei_limit>0)  //有积分限幅
	{		
		ei_lim_val = LIMIT(data->ei,-data->ei_limit,data->ei_limit);
	}
	else
	{
		ei_lim_val = data->ei;
	}	
	
	data->out = (data->in_est + ei_lim_val); //估计值＋积分值作为输出
	
	data->e = data->fix_ki *(data->in_obs - data->out);  //计算误差

	data->ei += data->e *dT; //积分


}

void fix_inte_filter(float dT,_fix_inte_filter_st *data)
{
	
	data->out += (data->in_est_d + data->e ) *dT;   ////积分
	
	data->e = data->fix_kp *(data->in_obs - data->out);  ////求误差

	if(data->e_limit>0)
	{		
		data->e = LIMIT(data->e,-data->e_limit,data->e_limit);  ////限幅
	}
	
	
}


