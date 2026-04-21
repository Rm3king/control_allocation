#include "Motor.h"
#include "DUT_Data.h"
#include "DUT_Math.h"
#include "Bsp_PwmOut.h"
#include "DUT_RC.h"
#include "DUT_Icm.h"
#include "Loc_Ctrl.h"
#include "Att_Ctrl.h"
#include "APP_Power.h"
//_motor_st motor;

/*
ml1(w2)/ml2(w3) 	mr1(w4)/mr2(w1)
						\   	  /
						 \ 	   /
							\   /
							  |
								|
								|
							m5(w5)
*/




//电机控制直接幅值变量
s16 motor[8];
s16 motor_step[8];

//float atan_x, atan_y;

extern s16 APP_RC_CH[CH_NUM];

extern _output_Force F_out;//定义输出xz合力
extern _output_t_b  Out_T_b;//输出三轴转矩body
//float motor_lpf[MOTORSNUM];

//定义动力分配输出结构体
//_mc_st mc;
//倾转旋翼动力分配结构体在其他文件定义

static u16 motor_prepara_cnt;

float cf = 0.0211f; //共轴电机反扭系数0.0170813f
float cb = 0.0151; //尾部电机反扭系数0.0154618f

float lf = 0.07;//共轴电机安装位置x方向0.081f///0.10f   0.08  
float ls = 0.26f; //共轴电机安装位置y方向
float lb = 0.31f; //尾部电机安装位置x方向0.24f 总0.325//0.225f 0.245
float la = 0.03f;//0.0142f

float A; //中间系数
float B; //中间系数

float F1; //电机1推力 右下 逆时针
float F2; //电机2推力 左上 逆时针
float F3; //电机3推力 左下 顺时针
float F4; //电机4推力 右上 顺时针
float F5; //电机5推力  后  逆时针

float alpha_r; //右倾转角度	向后为正	
float alpha_l; //左倾转角度	向后为正	

float C,D,E,F;

u8 last_unlock;

float tau_pitch; //电机5推力
float Health_Fac = 1.0f;

float K_thr;

float mix[5][7];
float mixf[5][6]; //故障后的混控矩阵
float mixt[7][5];
float mixtf[6][5];
float wu[7][7]={0.0f};
float wuf[6][6]={0.0f};

float mix4[7][5];
float mix5[5][5];
float mix5_inv[5][5];
float mix6[7][5];


float mix4f[6][5];
float mix5f[5][5];
float mix5f_inv[5][5];
float mix6f[6][5];

float wa=0.02f;
float wb=1.0f;

float diag_value[7]={0.03f,1.0f,0.03f,1.0f,1.0f,1.0f,1.0f};
float diag_valuef[6]={1.0f,1.0f,0.03f,1.0f,1.0f,1.0f};

float command[7]={0.0f};

float ar_old, al_old;
float alpha_f;

float Fr, tau_r;
int inv_idx;

float w14, w23,w4_1,w3_2;

float Fl,tau_l;
float ub_rol,ub_pit,ub_yaw;

extern float ar_ob;

float flag_stuck = 0.0f;
float 		alpha_cmd2;


u16 IDLING;//10*Ano_Parame.set.idle_speed_pwm  //200，待机死区
void Motor_Ctrl_Task(u8 dT_ms)
{
	u8 i;
	
	float l_fix;
	float lf_fix;	
	float lb_fix;
	/*********************************************************************************************/
	/****************************************倾转旋翼*********************************************/
	
	//解锁，依次启动电机进行怠速
	if(Get_LockStatus()!=1)
	{		
		//怠速速度 200
		IDLING = 10*LIMIT(Para.set.idle_speed_pwm,0,30)/2;
		//未启动完成，进行启动
		if(Get_Motor_State() == 0)
		{
			motor_prepara_cnt += dT_ms; //dT为运行周期，默认为2ms
			
			if(Get_Motor_State() == 0)
			{		
				if(motor_prepara_cnt<150)//解锁舵机归中
				{
					motor[5] = 500;//500归中，行程150
					motor[6] = 500;
				}
				else if(motor_prepara_cnt<300)
				{
					motor[0] = IDLING; //一号电机(右上)速度赋值为200
				}
				else if(motor_prepara_cnt<600)
				{
					motor[1] = IDLING;//二号电机适用通道6
				}
				else if(motor_prepara_cnt<900)
				{
					motor[2] = IDLING; //三号电机(左上)速度赋值为200
				}	
				else if(motor_prepara_cnt<1200)
				{	
					motor[3] = IDLING; //四号电机(左下)速度赋值为200
				}
				else if(motor_prepara_cnt<1500)
				{	
					motor[4] = IDLING; //五号电机(后方)速度赋值为200
				}
				else //电机控制交由控制器输出控制
				{
					Set_Motor_State(1);                //设置马达为怠速状态后，将马达状态置为可用
					motor_prepara_cnt = 0;
					
					last_unlock = 1;
				}
			}
			
		}	
	}
	else //非解锁状态，解除控制器控制权限
	{
		Set_Motor_State(0);                //锁定电机
		if(last_unlock == 1)
		{
			GYRO_Offset_CALI();//唤起陀螺仪叫转
			last_unlock = 0;
		}
	}
	
	//控制器控制		
	//if(Get_Motor_State() == 0)
	if(Get_Motor_State() == 1)
	{	
			 
		
	  /****************************************伪逆混控**********************************************/
	//		  Wu*MIX'*inv(MIX*Wu*MIX')*[Fxb; Fzb; tau_phi; tau_theta; tau_psi];  wu 权重矩阵
		
		mix[0][0]=-1.0f; mix[0][1]= 0.0f;mix[0][2]=-1.0f;mix[0][3]= 0.0f;mix[0][4]=0.0f;mix[0][5]=0.0f;mix[0][6]= 0.0f;
		mix[1][0]= 0.0f; mix[1][1]=-1.0f;mix[1][2]= 0.0f;mix[1][3]=-1.0f;mix[1][4]=0.0f;mix[1][5]=0.0f;mix[1][6]=-1.0f;
		mix[2][0]= 0.0f; mix[2][1]=-1.0f*ls;mix[2][2]=0.0f;mix[2][3]=ls;mix[2][4]=-cf*my_sin(ar_old)/my_cos(ar_old);mix[2][5]=-cf*my_sin(al_old)/my_cos(al_old);mix[2][6]=0.0f;
		mix[3][0]=0.0f; mix[3][1]=lf;mix[3][2]=0.0f;mix[3][3]=lf;mix[3][4]=0.0f;mix[3][5]=0.0f;mix[3][6]=-lb;
		mix[4][0]=ls; mix[4][1]=0.0f;mix[4][2]=-ls;mix[4][3]=0.0f;mix[4][4]=-cf;mix[4][5]=-cf;mix[4][6]=cb;


      for (int i = 0; i < 7; i++) {
        wu[i][i] = diag_value[i];
    }
			
		alpha_f = -ar_ob*deg2rad;
		//alpha_f = -3.0f*deg2rad*1.0f;
		
		//alpha_f = -(APP_RC_CH[AUX4] + 500.0f)/1000.0f*5.0f*deg2rad;
		
		mixf[0][0]=-my_sin(alpha_f); mixf[0][1]= -my_sin(alpha_f);mixf[0][2]=-1.0f;mixf[0][3]= 0.0f;mixf[0][4]=0.0f;mixf[0][5]=0.0f;
		mixf[1][0]=-my_cos(alpha_f); mixf[1][1]=-my_cos(alpha_f);mixf[1][2]= 0.0f;mixf[1][3]=-1.0f;mixf[1][4]=0.0f;mixf[1][5]=-1.0f;
		mixf[2][0]= -my_cos(alpha_f)*ls + cf*my_sin(alpha_f); mixf[2][1]=-my_cos(alpha_f)*ls - cf*my_sin(alpha_f);mixf[2][2]=0.0f;mixf[2][3]=ls;mixf[2][4]=-cf*my_sin(al_old)/my_cos(al_old);mixf[2][5]=0.0f;
		mixf[3][0]=my_cos(alpha_f)*lf; mixf[3][1]=my_cos(alpha_f)*lf;mixf[3][2]=0.0f;mixf[3][3]=lf;mixf[3][4]=0.0f;mixf[3][5]=-lb;
		mixf[4][0]=my_sin(alpha_f)*ls + cf*my_cos(alpha_f); mixf[4][1]=my_sin(alpha_f)*ls - cf*my_cos(alpha_f);mixf[4][2]=-ls;mixf[4][3]=0.0f;mixf[4][4]=-cf;mixf[4][5]=cb;
    
		  for (int i = 0; i < 6; i++) {
        wuf[i][i] = diag_valuef[i];
    }
    
		
        if (flag_stuck<0.5f)
    {
	  matrix_transpose(mix, mixt);
		matrix_multiplication775(wu, mixt, mix4);
		matrix_multiplication575(mix, mix4, mix5);
		inv_idx = matrix_inverse_5x5(mix5, mix5_inv);
    matrix_multiplication755(mix4, mix5_inv,mix6);
		
		
		command[0] = mix6[0][0]*F_out.Fx_b + mix6[0][1]*F_out.Fz_b + mix6[0][2]*Out_T_b.T_x +  mix6[0][3]*Out_T_b.T_y +mix6[0][4]*Out_T_b.T_z; //(F1+F4)*sin(ar)
		command[1] = mix6[1][0]*F_out.Fx_b + mix6[1][1]*F_out.Fz_b + mix6[1][2]*Out_T_b.T_x +  mix6[1][3]*Out_T_b.T_y +mix6[1][4]*Out_T_b.T_z; //(F1+F4)*cos(ar)
		command[2] = mix6[2][0]*F_out.Fx_b + mix6[2][1]*F_out.Fz_b + mix6[2][2]*Out_T_b.T_x +  mix6[2][3]*Out_T_b.T_y +mix6[2][4]*Out_T_b.T_z; //(F2+F3)*sin(al)
		command[3] = mix6[3][0]*F_out.Fx_b + mix6[3][1]*F_out.Fz_b + mix6[3][2]*Out_T_b.T_x +  mix6[3][3]*Out_T_b.T_y +mix6[3][4]*Out_T_b.T_z; //(F2+F3)*cos(al)
		command[4] = mix6[4][0]*F_out.Fx_b + mix6[4][1]*F_out.Fz_b + mix6[4][2]*Out_T_b.T_x +  mix6[4][3]*Out_T_b.T_y +mix6[4][4]*Out_T_b.T_z; //(F4-F1)*cos(ar)
		command[5] = mix6[5][0]*F_out.Fx_b + mix6[5][1]*F_out.Fz_b + mix6[5][2]*Out_T_b.T_x +  mix6[5][3]*Out_T_b.T_y +mix6[5][4]*Out_T_b.T_z; //(F3-F2)*cos(al)
		command[6] = mix6[6][0]*F_out.Fx_b + mix6[6][1]*F_out.Fz_b + mix6[6][2]*Out_T_b.T_x +  mix6[6][3]*Out_T_b.T_y +mix6[6][4]*Out_T_b.T_z; //F5
		
		alpha_r = my_atan(command[1], command[0]);
		alpha_l = my_atan(command[3], command[2]);
		
		w14 = command[1]/my_cos(alpha_r);
		w23 = command[3]/my_cos(alpha_l);
		w4_1 = command[4]/my_cos(alpha_r);
		w3_2 = command[5]/my_cos(alpha_l);
		
		F5 = command[6];
	  F1 = 0.5f*(w14-w4_1);
		F4 = 0.5f*(w14+w4_1);
		F2 = 0.5f*(w23-w3_2);
		F3 = 0.5f*(w23+w3_2);
	}

         else 
				{
			
		matrix_transpose6(mixf, mixtf);
		matrix_multiplication665(wuf, mixtf, mix4f);
		matrix_multiplication565(mixf, mix4f, mix5f);
		inv_idx = matrix_inverse_5x5(mix5f, mix5f_inv);
    matrix_multiplication655(mix4f, mix5f_inv,mix6f);
		
		command[0] = mix6f[0][0]*F_out.Fx_b + mix6f[0][1]*F_out.Fz_b + mix6f[0][2]*Out_T_b.T_x +  mix6f[0][3]*Out_T_b.T_y +mix6f[0][4]*Out_T_b.T_z; //F1
		command[1] = mix6f[1][0]*F_out.Fx_b + mix6f[1][1]*F_out.Fz_b + mix6f[1][2]*Out_T_b.T_x +  mix6f[1][3]*Out_T_b.T_y +mix6f[1][4]*Out_T_b.T_z; //F4
		command[2] = mix6f[2][0]*F_out.Fx_b + mix6f[2][1]*F_out.Fz_b + mix6f[2][2]*Out_T_b.T_x +  mix6f[2][3]*Out_T_b.T_y +mix6f[2][4]*Out_T_b.T_z; //(F2+F3)*sin(al)
		command[3] = mix6f[3][0]*F_out.Fx_b + mix6f[3][1]*F_out.Fz_b + mix6f[3][2]*Out_T_b.T_x +  mix6f[3][3]*Out_T_b.T_y +mix6f[3][4]*Out_T_b.T_z; //(F2+F3)*cos(al)
		command[4] = mix6f[4][0]*F_out.Fx_b + mix6f[4][1]*F_out.Fz_b + mix6f[4][2]*Out_T_b.T_x +  mix6f[4][3]*Out_T_b.T_y +mix6f[4][4]*Out_T_b.T_z; //(F3-F2)*cos(al)
		command[5] = mix6f[5][0]*F_out.Fx_b + mix6f[5][1]*F_out.Fz_b + mix6f[5][2]*Out_T_b.T_x +  mix6f[5][3]*Out_T_b.T_y +mix6f[5][4]*Out_T_b.T_z; //F5

		
		alpha_l = my_atan(command[3], command[2]);
		
		w23 = command[3]/my_cos(alpha_l);
		w3_2 = command[4]/my_cos(alpha_l);
		
		F5 = command[5];
	  F1 = command[0];
		F4 = command[1];
		F2 = 0.5f*(w23-w3_2);
		F3 = 0.5f*(w23+w3_2);
		
		alpha_r = -4.0f*deg2rad*1.0f;
		}
		

		
		alpha_cmd2 = alpha_r;
		
		
		        if (APP_RC_CH[AUX2]>0)
    {
			alpha_r = -4.0f*deg2rad*1.0f;
			
			if (ABS(alpha_cmd2*rad2deg+ar_ob)>0.3)
			{flag_stuck = 1.0f;}
		}
		
		if (flag_stuck>0.5f)
		{
		flag_stuck = 1.0f;
		}
	
	if(APP_RC_CH[CH_THR]<-100)
	{
		alpha_r = 0.0f;
		alpha_l = 0.0f;
	}
	
			Fr = F1+F4;
	 tau_r = cf*(F4-F1);
	Fl = F2+F3;
	tau_l = cf*(F3-F2);
	
	 if( alpha_r < -45.0f*deg2rad)
   {
		alpha_r = -45.0f*deg2rad;
   } else if( alpha_r > 20.0f*deg2rad)
	 {
		alpha_r = 20.0f*deg2rad;
	 } else{
	 }
	 
	 if( alpha_l < -45.0f*deg2rad)
   {
		alpha_l = -45.0f*deg2rad;
   } else if( alpha_l > 25.0f*deg2rad){
		alpha_l = 25.0f*deg2rad;
	 } else{
	 }
	 
	 if( F1 < 0)
   {
		F1 = 0;
   } 
		if( F1 < 0)
   {
		F1 = 0;
   } 
	 	if( F2 < 0)
   {
		F2 = 0;
   }
		if( F3 < 0)
   {
		F3 = 0;
   }
	 	if( F4 < 0)
   {
		F4 = 0;
   }
	 	if( F5 < 0)
   {
		F5 = 0;
   }

	 
	 ar_old = alpha_r;
	 al_old = alpha_l;
	 
	 
	 ub_rol = -Fr*ls+Fl*my_cos(alpha_l)*ls -tau_l*my_sin(alpha_l);
   ub_pit = Fr*lf+Fl*my_cos(alpha_l)*lf -F5*lb;
   ub_yaw = -Fl*my_sin(alpha_l)*ls + F5*cb+tau_r-tau_l*my_cos(alpha_l);

	//alpha_r = -(APP_RC_CH[AUX4] + 500.0f)/1000.0f*5.0f*deg2rad;
	 
	//	K_thr = -(Get_Plane_Votage()-12.2f)*0.12 +1.0f;  //11.2 1.2  12.4 1.0
	 K_thr = -(Get_Plane_Votage()-24.6f)*0.12 +1.0f; 


		motor_step[0] = F1/(0.011f*1.0f)*(1.1f)*K_thr; //对应w1 右下  wi是电机不是旋翼   1.7
		motor_step[1] = F2/(0.011f*1.0f)*(1.1f)*K_thr; //对应w2 左上 电机适用通道6
		motor_step[2] = F3/(0.011f*1.0f)*(1.1f)*K_thr; //对应w3 左下
		motor_step[3] = F4/(0.011f*1.0f)*(1.1f)*K_thr; //对应w4 右上
		motor_step[4] = F5/(0.017f*1.0f)*(1.0f)*K_thr;
//		motor_step[4] = F5/(0.005693)*1.0f;// 0.6621*0.001*9.8065    0.00526
//		motor_step[4] = sqrt(F5/(0.0008529*0.001*9.8065*0.8f))-100.0f;//0.001148*0.001*9.8065
		motor_step[5] =   -alpha_r*rad2deg*500.0f/45.0f+500.0f; //右侧舵机 左右大小一致，方向相反,两个正负号可能需要调换
		motor_step[6] =    alpha_l*rad2deg*500.0f/45.0f+500.0f; //左侧舵机 左右大小一致，方向相反，向后转为正



		
		for(i=0;i<5;i++)
		{	
			motor_step[i] = LIMIT(motor_step[i],IDLING,1000);//限制在00-1000之间
//			motor_lpf[i] += 0.5f *(motor_step[i] - motor_lpf[i]);
		}
	

	}
	
   
	
	//将输出实际分配给电机
	for(i=0;i<5;i++)
	{
			//22222222电调校准

		if(Get_LockStatus()!=1)
		{
			if(Get_Motor_State() == 1) //解锁且启动完成才会把控制器结果分配给输出
			{
				
					motor[i] = LIMIT(motor_step[i],IDLING,999);
			}
		}
		else //没解锁输出全都拉成0
		{		
			motor[i] = 0;
		}
    ////////////////////////////////////////////////////////////////		
	}
	
//旋翼失效故障	
//	Health_Fac = 1.0f - (APP_RC_CH[AUX4] + 500.0f)/1000.f;
//	//Health_Fac=1.0f;
//	Health_Fac = LIMIT(Health_Fac,0.0,1.0);
//	
//	
//	motor[1] = motor[1] * Health_Fac;
//	motor[1] = LIMIT(motor[1],0,1000);

	
	//分配舵机输出
	if(Get_LockStatus()!=1)
	{
		if(Get_Motor_State() == 1) //解锁且启动完成才会把控制器结果分配给输出
		{
			motor[5] = LIMIT(motor_step[5],0,1000); //需要修改限幅！//右侧舵机//+向后
			motor[6] = LIMIT(motor_step[6],0,1000); //需要修改限幅！//-向后
		}
	}
	else //没解锁
	{
		motor[5] = 500; //归中，需调整//右侧舵机
		motor[6] = 500; //归中，需调整
	} 
	

	//配置输出
	for(u8 i =0;i<8;i++)
	{
//		if(i<5) //给电机输出分配
			Bsp_Motor_PWMSet(i,motor[i]);
//		else //给舵机分配输出
//			Bsp_Motor_PWMSet(i+1,motor[i]);
	}
	/////////////////////////////////////////////////

/*****************************************************************************************************/
//#define Cali_Set_ESC    注释掉:正常 or 取消注释：电调校准
/*****************************************************************************************************/
//#define Cali_Set_ESC
#ifdef Cali_Set_ESC
	//配置输出
	for(u8 i =0;i<5;i++)
	{
		motor[i] = Get_APP_RC_CH()[CH_THR]+500;
		Bsp_Motor_PWMSet(i,motor[i]);
	}
	
#endif

}
/**********************************************************************************************************
*函 数 名: Get_Motor_CN
*功能说明: 获取四个马达的PWM值
*形    参: 马达选择
*返 回 值: 对应马达PWM值
**********************************************************************************************************/
s32 Get_Motor_CN(u8 choice)
{
	return motor[choice];
}